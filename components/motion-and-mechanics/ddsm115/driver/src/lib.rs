#![no_std]

use core::time::Duration;
use phoxal::{
    api::{AngularVelocity, Error},
    capabilities::rotation::{EncoderServer, EncoderState, MotorServer},
    physical::{Measurement, Validity},
};

#[phoxal::ports]
pub struct Ports {
    pub motor: MotorServer,
    pub encoder: EncoderServer,
}

impl Ports {
    fn request(&mut self) -> Result<Option<(AngularVelocity, Duration)>, Error> {
        const MAX_SPEED: f64 = 200. * core::f64::consts::TAU / 60.;
        match self.motor.velocity.latest()? {
            Some(command) if command.value.velocity.0.abs() <= MAX_SPEED => {
                Ok(Some((command.value.velocity, command.valid_until())))
            }
            Some(_) => Err(Error::OutOfRange),
            None => Ok(None),
        }
    }
}

/// Apply the velocity request under the command and encoder deadlines, then publish this sample.
pub fn update(
    ports: &mut Ports,
    encoder: Measurement<EncoderState>,
    apply: impl FnOnce(Option<(AngularVelocity, Duration)>) -> Result<(), Error>,
) -> Result<(), Error> {
    if encoder.validity != Validity::Fresh || encoder.value.is_none() {
        return apply(None);
    }
    let request = match ports.request() {
        Ok(request) => request.map(|(actuation, deadline)| {
            let deadline = deadline.min(Duration::from_nanos(encoder.valid_until_ns));
            (actuation, deadline)
        }),
        Err(error) => {
            apply(None)?;
            return Err(error);
        }
    };
    apply(request)?;
    ports
        .encoder
        .state
        .publish_measurement(encoder, |mut state| {
            let turn = core::f64::consts::TAU;
            let angle = state.position.0 % turn;
            state.position.0 = if angle < 0. { angle + turn } else { angle };
            state
        })
}
