#![no_std]

use phoxal::api::Error;
use phoxal_green_led::Ports;

pub struct Hardware;

impl Hardware {
    /// This indicator model has no physical output binding.
    pub fn new(_: Ports) -> Result<Self, Error> {
        Err(Error::Unavailable)
    }
}
