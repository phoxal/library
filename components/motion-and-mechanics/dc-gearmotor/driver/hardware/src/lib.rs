#![no_std]

use phoxal::api::Error;
use phoxal_bench_gearmotor::Ports;

pub struct Hardware;

impl Hardware {
    /// No physical motor or Encoder transport is implemented for this Component.
    pub fn new(_: Ports) -> Result<Self, Error> {
        Err(Error::Unavailable)
    }
}
