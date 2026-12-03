#![no_std]

use phoxal::api::Error;
use phoxal_worklight_20w::Ports;

pub struct Hardware;

impl Hardware {
    /// The simulated floodlight has no physical output transport.
    pub fn new(_: Ports) -> Result<Self, Error> {
        Err(Error::Unavailable)
    }
}
