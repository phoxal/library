#![no_std]

use phoxal::api::Error;
use phoxal_review_arm::Ports;

pub struct Hardware;

impl Hardware {
    /// This arm model has no physical servo transport or calibration.
    pub fn new(_: Ports) -> Result<Self, Error> {
        Err(Error::Unavailable)
    }
}
