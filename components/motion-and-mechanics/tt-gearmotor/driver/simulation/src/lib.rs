#![no_std]

use phoxal::{api::Error, driver::Context, physical::RotationalActuation, simulation::Provider};
use phoxal_tt_gearmotor::{Ports, update};

pub struct Simulation(Ports);

impl Provider for Simulation {
    type Ports = Ports;
    type Settings = ();

    fn new(ports: Self::Ports, _: ()) -> Result<Self, Error> {
        Ok(Self(ports))
    }

    fn tick(&mut self, context: &mut Context<'_>) -> Result<(), Error> {
        let shaft = RotationalActuation::binding("shaft_joint");
        update(&mut self.0, |target| {
            if let Some((torque, deadline)) = target {
                shaft.request_torque_until(context, torque, deadline)?;
            }
            Ok(())
        })
    }
}
