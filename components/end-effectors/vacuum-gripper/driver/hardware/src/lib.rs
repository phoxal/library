#![no_std]

use phoxal::api::Error;
use phoxal_vacuum_gripper::Ports;

pub struct Hardware;

impl Hardware {
    /// This model has no physical vacuum actuator binding.
    pub fn new(_: Ports) -> Result<Self, Error> {
        Err(Error::Unavailable)
    }
}
