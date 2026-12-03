#![no_std]

use phoxal::api::Error;
use phoxal_electric_gripper::Ports;

pub struct Hardware;

impl Hardware {
    /// The model has no physical jaw transport.
    pub fn new(_: Ports) -> Result<Self, Error> {
        Err(Error::Unavailable)
    }
}
