#![no_std]

use phoxal::capabilities::light::ContinuousLightServer;

#[phoxal::ports]
pub struct Ports {
    pub light: ContinuousLightServer,
}
