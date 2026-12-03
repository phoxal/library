#![no_std]

use core::{
    f64::consts::{PI, TAU},
    time::Duration,
};
use phoxal::{
    api::{Angle, AngularVelocity, Displacement, Error, Velocity},
    behavior::Context,
    capabilities::rotation::{EncoderClient, EncoderState},
    port::{Stamped, StateOut},
};
use phoxal_differential_api::{Odometry, WheelGeometry};

const MAXIMUM_ENCODER_SKEW: Duration = Duration::from_millis(10);
const MAXIMUM_ESTIMATE_LIFETIME: Duration = Duration::from_millis(35);

#[phoxal::ports]
pub struct Ports {
    pub left: EncoderClient,
    pub right: EncoderClient,
    pub estimate: StateOut<Odometry>,
}

pub struct WheelOdometry {
    ports: Ports,
    geometry: WheelGeometry,
    previous: Option<(Duration, f64, f64)>,
    x: f64,
    y: f64,
    heading: f64,
}

#[phoxal::behavior(ports = Ports, settings = WheelGeometry)]
impl WheelOdometry {
    fn new(ports: Self::Ports, geometry: Self::Settings) -> Result<Self, &'static str> {
        geometry.validate()?;
        Ok(Self {
            ports,
            geometry,
            previous: None,
            x: 0.,
            y: 0.,
            heading: 0.,
        })
    }

    #[phoxal::step(hz = 200)]
    fn integrate(&mut self, context: &Context) -> Result<(), Error> {
        let (Some(left), Some(right)) = (
            self.ports.left.state.latest()?,
            self.ports.right.state.latest()?,
        ) else {
            return Ok(());
        };
        let now = context.now();
        let Some(pair) = aligned_pair(&left, &right, now) else {
            return Ok(());
        };
        let time = pair.anchor.published_at;
        let [left_angle, right_angle] = pair.angles;
        let [left_forward, right_forward] = self.geometry.forward_signs();
        if let Some((previous, old_left, old_right)) = self.previous {
            if time <= previous {
                return Ok(());
            }
            // A longer gap could conceal a half turn, making an absolute encoder ambiguous.
            if (time - previous).as_secs_f64() * self.geometry.maximum_wheel_speed.0 >= PI {
                return Err(Error::Unavailable);
            }
            let left_distance =
                delta(old_left, left_angle) * self.geometry.wheel_radius.0 * left_forward;
            let right_distance =
                delta(old_right, right_angle) * self.geometry.wheel_radius.0 * right_forward;
            let half_yaw = (right_distance - left_distance) / (2. * self.geometry.track_width.0);
            let distance = (left_distance + right_distance) / 2.;
            let chord = if half_yaw.abs() < 1e-8 {
                distance
            } else {
                distance * libm::sin(half_yaw) / half_yaw
            };
            let mid_heading = self.heading + half_yaw;
            self.x += chord * libm::cos(mid_heading);
            self.y += chord * libm::sin(mid_heading);
            self.heading += 2. * half_yaw;
        }
        self.previous = Some((time, left_angle, right_angle));
        let left_speed = left.value.velocity.0 * self.geometry.wheel_radius.0 * left_forward;
        let right_speed = right.value.velocity.0 * self.geometry.wheel_radius.0 * right_forward;
        self.ports.estimate.publish_derived(
            Odometry {
                x: Displacement(self.x),
                y: Displacement(self.y),
                heading: Angle(self.heading),
                forward: Velocity((left_speed + right_speed) / 2.),
                yaw: AngularVelocity((right_speed - left_speed) / self.geometry.track_width.0),
                sampled_at_ns: u64::try_from(time.as_nanos()).map_err(|_| Error::OutOfRange)?,
            },
            pair.anchor,
            pair.valid_until,
        )
    }
}

struct AlignedPair<'a> {
    anchor: &'a Stamped<EncoderState>,
    angles: [f64; 2],
    valid_until: Duration,
}

fn aligned_pair<'a>(
    left: &'a Stamped<EncoderState>,
    right: &'a Stamped<EncoderState>,
    now: Duration,
) -> Option<AlignedPair<'a>> {
    let remaining = left
        .remaining_validity(now)?
        .min(right.remaining_validity(now)?)
        .min(MAXIMUM_ESTIMATE_LIFETIME);
    if left.published_at.abs_diff(right.published_at) > MAXIMUM_ENCODER_SKEW {
        return None;
    }

    // Both samples are genuine. Project only the later angle back to the earlier
    // capture, using its measured velocity over the bounded interval.
    let anchor = if left.published_at <= right.published_at {
        left
    } else {
        right
    };
    let angle_at = |sample: &Stamped<EncoderState>| {
        let elapsed = (sample.published_at - anchor.published_at).as_secs_f64();
        let travel = sample.value.velocity.0 * elapsed;
        let angle = sample.value.position.0;
        if !angle.is_finite() || !travel.is_finite() || travel.abs() >= PI {
            return None;
        }
        let wrapped = (angle - travel) % TAU;
        Some(if wrapped < 0. { wrapped + TAU } else { wrapped })
    };
    Some(AlignedPair {
        anchor,
        angles: [angle_at(left)?, angle_at(right)?],
        valid_until: now.saturating_add(remaining),
    })
}

fn delta(previous: f64, current: f64) -> f64 {
    let delta = current - previous;
    if delta > PI {
        delta - TAU
    } else if delta < -PI {
        delta + TAU
    } else {
        delta
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(time_ms: u64, deadline_ms: u64, angle: f64, velocity: f64) -> Stamped<EncoderState> {
        Stamped {
            value: EncoderState {
                position: Angle(angle),
                velocity: AngularVelocity(velocity),
            },
            published_at: Duration::from_millis(time_ms),
            valid_until: Some(Duration::from_millis(deadline_ms)),
        }
    }

    #[test]
    fn aligns_to_earlier_capture_across_a_wrap_and_keeps_both_deadlines() {
        let early = sample(10, 40, 0.4, -2.);
        let late = sample(15, 30, 0.005, 2.);
        for (samples, later_index) in [([&early, &late], 1), ([&late, &early], 0)] {
            let pair = aligned_pair(samples[0], samples[1], Duration::from_millis(20)).unwrap();
            assert!(core::ptr::eq(pair.anchor, &early));
            assert!((pair.angles[later_index] - (TAU - 0.005)).abs() < 1e-12);
            assert_eq!(pair.angles[1 - later_index], 0.4);
            assert_eq!(pair.valid_until, Duration::from_millis(30));
        }
    }

    #[test]
    fn rejects_expired_future_ambiguous_and_excessively_skewed_pairs() {
        let early = sample(10, 40, 0.4, -2.);
        let now = Duration::from_millis(20);
        assert!(aligned_pair(&early, &sample(15, 20, 0.5, 2.), now).is_none());
        assert!(aligned_pair(&early, &sample(21, 40, 0.5, 2.), now).is_none());
        assert!(
            aligned_pair(&early, &sample(21, 40, 0.5, 2.), Duration::from_millis(25)).is_none()
        );
        assert!(aligned_pair(&early, &sample(15, 40, 0.5, 1000.), now).is_none());
        assert!(aligned_pair(&early, &sample(15, 40, 0.5, f64::NAN), now).is_none());
    }
}
