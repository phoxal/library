#![no_std]

use phoxal::capabilities::camera::{DepthCameraServer, RgbCameraServer};

#[phoxal::ports]
pub struct Ports {
    pub rgb: RgbCameraServer,
    pub depth: DepthCameraServer,
}
