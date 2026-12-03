#![no_std]
//! Independent sampled position control for the two opposed jaw slides.

use core::time::Duration;
use phoxal::{
    api::{Displacement, Error, Force},
    driver::Context,
    physical::{LinearActuation, LinearEncoder, Validity},
    simulation::Provider,
};
use phoxal_electric_gripper::{GripCommand, Ports};

pub struct Simulation {
    ports: Ports,
}

impl Provider for Simulation {
    type Ports = Ports;
    type Settings = ();

    fn new(ports: Ports, _: ()) -> Result<Self, Error> {
        Ok(Self { ports })
    }

    fn tick(&mut self, context: &mut Context<'_>) -> Result<(), Error> {
        let (target, close_until) = if let Some(command) = self.ports.grip.latest()?
            && let GripCommand::Close(Displacement(travel)) = command.value
        {
            if !(0. ..=0.035).contains(&travel) {
                return Err(Error::OutOfRange);
            }
            (travel, Some(command.valid_until()))
        } else {
            (0., None)
        };

        let now = Duration::from_nanos(context.now_ns());
        for jaw in ["left_slide", "right_slide"] {
            let sample = LinearEncoder::binding(jaw).read(context);
            let (Validity::Fresh, Some(Displacement(position))) = (sample.validity, sample.value)
            else {
                continue;
            };
            let sample_until = Duration::from_nanos(sample.valid_until_ns);
            let deadline = close_until.map_or(sample_until, |until| until.min(sample_until));
            if deadline <= now {
                continue;
            }
            let force = Force(((target - position) * 1800.).clamp(-20., 20.));
            LinearActuation::binding(jaw).request_force_until(context, force, deadline)?;
        }
        Ok(())
    }
}
