#![no_std]

use phoxal::api::{Angle, AngularVelocity, Displacement, Velocity};

/// Desired body velocity along +X and yaw rate about +Z.
#[phoxal::payload]
#[derive(Clone, Copy)]
pub struct Drive {
    pub forward: Velocity,
    pub yaw: AngularVelocity,
}

/// Pose and velocity relative to the starting position in this Run.
#[phoxal::payload]
#[derive(Clone, Copy)]
pub struct Odometry {
    pub x: Displacement,
    pub y: Displacement,
    pub heading: Angle,
    pub forward: Velocity,
    pub yaw: AngularVelocity,
    pub sampled_at_ns: u64,
}

#[phoxal::settings]
pub struct WheelGeometry {
    /// Radius from the wheel axle to its rolling surface.
    pub wheel_radius: Displacement,
    /// Distance between the left and right wheel centres.
    pub track_width: Displacement,
    /// Limit for each wheel.
    #[setting(default = "20.0")]
    pub maximum_wheel_speed: AngularVelocity,
    /// Forward travel decreases the left Encoder angle.
    #[setting(default = "false")]
    pub left_reversed: bool,
    /// Forward travel decreases the right Encoder angle.
    #[setting(default = "true")]
    pub right_reversed: bool,
}

impl WheelGeometry {
    pub fn validate(&self) -> Result<(), &'static str> {
        if [
            self.wheel_radius.0,
            self.track_width.0,
            self.maximum_wheel_speed.0,
        ]
        .into_iter()
        .all(|value| value.is_finite() && value > 0.)
        {
            Ok(())
        } else {
            Err("wheel radius, track width and wheel speed limit must be positive and finite")
        }
    }

    pub fn forward_signs(&self) -> [f64; 2] {
        [self.left_reversed, self.right_reversed].map(|reversed| if reversed { -1. } else { 1. })
    }
}
