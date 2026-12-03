#![no_std]

extern crate alloc;

use alloc::string::String;
use core::time::Duration;
use phoxal::{
    api::Error,
    hardware::{GpioOutput, Grants, Provider},
};
use phoxal_blue_led::Ports;

pub struct Resources {
    pub output: GpioOutput,
}

pub struct Hardware {
    ports: Ports,
    output: GpioOutput,
    applied: Option<(bool, Duration)>,
}

impl Provider for Hardware {
    type Ports = Ports;
    type Settings = ();
    type Resources = Resources;

    fn bind_resources(grants: &mut impl Grants) -> Result<Self::Resources, String> {
        Ok(Resources {
            output: grants.gpio_output("output")?,
        })
    }

    fn new(ports: Ports, resources: Resources, _: ()) -> Result<Self, Error> {
        Ok(Self {
            ports,
            output: resources.output,
            applied: None,
        })
    }

    fn tick(&mut self, _: Duration) -> Result<(), Error> {
        let Some(command) = self.ports.light.set.latest()? else {
            return Ok(());
        };
        let requested = (command.value.on, command.light_effect_until());
        if self.applied != Some(requested) {
            match self.output.write_until(requested.0, requested.1) {
                Ok(()) => self.applied = Some(requested),
                Err(Error::Expired) => (),
                Err(error) => return Err(error),
            }
        }
        Ok(())
    }
}
