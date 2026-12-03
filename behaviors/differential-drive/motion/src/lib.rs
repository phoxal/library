#![no_std]

use phoxal::{
    api::{AngularVelocity, Error},
    capabilities::rotation::{MotorClient, SetVelocity},
    port::ContinuousCommandIn,
};
use phoxal_differential_api::{Drive, WheelGeometry};

#[phoxal::ports]
pub struct Ports {
    pub drive: ContinuousCommandIn<Drive>,
    pub left: MotorClient,
    pub right: MotorClient,
}

pub struct DifferentialDrive {
    ports: Ports,
    geometry: WheelGeometry,
}

#[phoxal::behavior(ports = Ports, settings = WheelGeometry)]
impl DifferentialDrive {
    fn new(ports: Self::Ports, geometry: Self::Settings) -> Result<Self, &'static str> {
        geometry.validate()?;
        Ok(Self { ports, geometry })
    }

    #[phoxal::on(drive)]
    fn command(&mut self) -> Result<(), Error> {
        let Some(command) = self.ports.drive.latest()? else {
            return Ok(());
        };
        let turn = command.value.yaw.0 * self.geometry.track_width.0 / 2.;
        let left = (command.value.forward.0 - turn) / self.geometry.wheel_radius.0;
        let right = (command.value.forward.0 + turn) / self.geometry.wheel_radius.0;
        if !left.is_finite() || !right.is_finite() {
            return Err(Error::OutOfRange);
        }
        // Scale both wheels together to preserve the requested curvature.
        let limit = self.geometry.maximum_wheel_speed.0;
        let scale = limit / limit.max(left.abs()).max(right.abs());
        let [left_forward, right_forward] = self.geometry.forward_signs();
        self.ports
            .left
            .velocity
            .forward(command.clone().map(|_| SetVelocity {
                velocity: AngularVelocity(left * scale * left_forward),
            }))?;
        self.ports
            .right
            .velocity
            .forward(command.map(|_| SetVelocity {
                velocity: AngularVelocity(right * scale * right_forward),
            }))
    }
}
