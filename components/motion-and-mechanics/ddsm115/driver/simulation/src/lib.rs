#![no_std]

use phoxal::{
    api::Error,
    driver::Context,
    physical::{RotationalActuation, RotationalEncoder},
    simulation::Provider,
};
use phoxal_ddsm115::{Ports, update};

pub struct Simulation(Ports);

impl Provider for Simulation {
    type Ports = Ports;
    type Settings = ();

    fn new(ports: Self::Ports, _: ()) -> Result<Self, Error> {
        Ok(Self(ports))
    }

    fn tick(&mut self, context: &mut Context<'_>) -> Result<(), Error> {
        let encoder = RotationalEncoder::binding("axle").sample(context);
        let actuation = RotationalActuation::binding("axle");
        update(&mut self.0, encoder, |request| match request {
            Some((speed, deadline)) => actuation.request_velocity_until(context, speed, deadline),
            None => Ok(()),
        })
    }
}
