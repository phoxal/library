#![no_std]

use core::{ops::Range, time::Duration};
use phoxal::{
    api::{Displacement, Error},
    behavior::Context,
    capabilities::camera::{DepthCameraClient, Image},
    port::StateOut,
};

const COVERAGE_SAMPLES_PER_AXIS: usize = 15;
const MAXIMUM_VALIDITY: Duration = Duration::from_millis(40);

#[phoxal::payload]
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ObstacleState {
    Unavailable,
    Clear { nearest: Displacement },
    Near { nearest: Displacement },
}

#[phoxal::settings]
pub struct Settings {
    /// Samples at or below this distance in metres report an obstacle.
    pub near_distance: Displacement,
    /// Minimum number of valid depth samples on the coverage grid before reporting clear.
    pub minimum_valid_samples: u16,
    /// Maximum frame age measured from capture, in nanoseconds.
    pub maximum_sample_age_ns: u64,
}

#[phoxal::ports]
pub struct Ports {
    pub depth: DepthCameraClient,
    pub obstacle: StateOut<ObstacleState>,
}

pub struct DepthObstacle {
    ports: Ports,
    settings: Settings,
}

#[phoxal::behavior(ports = Ports, settings = Settings)]
impl DepthObstacle {
    fn new(ports: Self::Ports, settings: Self::Settings) -> Result<Self, &'static str> {
        if !settings.near_distance.0.is_finite() || settings.near_distance.0 <= 0.0 {
            return Err("Near distance must be finite and positive");
        }
        if !(1..=COVERAGE_SAMPLES_PER_AXIS * COVERAGE_SAMPLES_PER_AXIS)
            .contains(&usize::from(settings.minimum_valid_samples))
        {
            return Err("Minimum valid sample count must be between 1 and 225");
        }
        if settings.maximum_sample_age_ns == 0 {
            return Err("Maximum frame age must be positive");
        }
        Ok(Self { ports, settings })
    }

    #[phoxal::step(hz = 50)]
    fn classify(&mut self, context: &Context) -> Result<(), Error> {
        let now = context.now();
        let estimate = self.ports.depth.frame.latest()?.and_then(|sample| {
            sample.remaining_validity(now)?;
            let deadline = sample
                .published_at
                .saturating_add(Duration::from_nanos(self.settings.maximum_sample_age_ns))
                .min(now.saturating_add(MAXIMUM_VALIDITY));
            if now >= deadline {
                return None;
            }
            let obstacle = classify_frame(&sample.value, &self.settings)?;
            Some((obstacle, sample, deadline))
        });
        if let Some((obstacle, source, deadline)) = estimate {
            self.ports
                .obstacle
                .publish_derived(obstacle, &source, deadline)
        } else {
            self.ports
                .obstacle
                .publish_for(ObstacleState::Unavailable, MAXIMUM_VALIDITY)
        }
    }
}

fn classify_frame(frame: &Image<u16>, settings: &Settings) -> Option<ObstacleState> {
    let width = usize::from(frame.width);
    let height = usize::from(frame.height);
    if width == 0 || height == 0 || frame.pixels.len() != width * height {
        return None;
    }

    // Narrow obstacles can fall between the coverage samples.
    let rows = central_span(height);
    let columns = central_span(width);
    let nearest_mm = frame
        .pixels
        .chunks_exact(width)
        .skip(rows.start)
        .take(rows.len())
        .flat_map(|row| row[columns.clone()].iter().copied())
        .filter(|depth| *depth != 0)
        .min()?;
    let nearest = Displacement(f64::from(nearest_mm) / 1000.0);
    if nearest.0 <= settings.near_distance.0 {
        return Some(ObstacleState::Near { nearest });
    }

    let minimum = usize::from(settings.minimum_valid_samples);
    let valid_samples = coverage_samples(height)
        .flat_map(|row| coverage_samples(width).map(move |column| row * width + column))
        .filter(|&pixel| frame.pixels[pixel] != 0)
        .take(minimum)
        .count();
    (valid_samples == minimum).then_some(ObstacleState::Clear { nearest })
}

fn central_span(size: usize) -> Range<usize> {
    size / 4..size - size / 4
}

fn coverage_samples(size: usize) -> impl Iterator<Item = usize> {
    let span = central_span(size);
    let length = span.len();
    let count = length.min(COVERAGE_SAMPLES_PER_AXIS);
    (0..count).map(move |index| span.start + ((2 * index + 1) * length) / (2 * count))
}

#[cfg(test)]
mod tests {
    extern crate alloc;

    use alloc::vec;
    use alloc::vec::Vec;

    use super::*;

    const WIDTH: usize = 640;
    const HEIGHT: usize = 360;

    fn classify(pixels: Vec<u16>) -> Option<ObstacleState> {
        classify_frame(
            &Image {
                width: WIDTH as u16,
                height: HEIGHT as u16,
                intrinsics: [462., 414., 320., 180.],
                pixels: pixels.into(),
            },
            &Settings {
                near_distance: Displacement(0.48),
                minimum_valid_samples: 4,
                maximum_sample_age_ns: 102_000_000,
            },
        )
    }

    #[test]
    fn thin_posts_are_detected_between_grid_columns_and_at_the_crop_edge() {
        for column in [330, 479] {
            assert!(!coverage_samples(WIDTH).any(|sample| sample == column));
            let mut pixels = vec![672; WIDTH * HEIGHT];
            for row in central_span(HEIGHT) {
                pixels[row * WIDTH + column] = 450;
            }
            assert_eq!(
                classify(pixels),
                Some(ObstacleState::Near {
                    nearest: Displacement(0.45)
                })
            );
        }
    }

    #[test]
    fn incomplete_coverage_cannot_clear_but_a_visible_near_return_blocks() {
        let mut pixels = vec![0; WIDTH * HEIGHT];
        pixels[180 * WIDTH + 330] = 672;
        assert_eq!(classify(pixels.clone()), None);
        pixels[180 * WIDTH + 330] = 450;
        assert_eq!(
            classify(pixels),
            Some(ObstacleState::Near {
                nearest: Displacement(0.45)
            })
        );
    }

    #[test]
    fn distant_returns_clear_only_with_coverage_inside_the_crop() {
        let mut pixels = vec![0; WIDTH * HEIGHT];
        for column in coverage_samples(WIDTH).take(4) {
            pixels[180 * WIDTH + column] = 672;
        }
        pixels[180 * WIDTH + 480] = 300;
        assert_eq!(
            classify(pixels),
            Some(ObstacleState::Clear {
                nearest: Displacement(0.672)
            })
        );
        assert_eq!(classify(vec![450; WIDTH * HEIGHT - 1]), None);
    }
}
