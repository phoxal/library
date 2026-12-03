#![no_std]
//! Read the downward contact force on the collector tray floor.

use phoxal::{
    api::Error,
    driver::Context,
    physical::{ContactForceSensor, Validity},
    simulation::Provider,
};
use phoxal_mobile_collector_tray::Ports;

// The modeled 47 g payload exerts about 0.46 N on the stationary floor.
const OCCUPIED_FORCE_N: f64 = 0.18;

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
        let sample = ContactForceSensor::binding("load").read(context);
        let now = context.now_ns();
        if sample.validity == Validity::Fresh
            && sample.sampled_at_ns <= now
            && now < sample.valid_until_ns
            && sample.value.is_some_and(|force| force.0.is_finite())
        {
            self.ports
                .occupied
                .publish_measurement(sample, |force| force.0 >= OCCUPIED_FORCE_N)?;
        }
        Ok(())
    }
}
