#![no_std]
//! Shared shaft velocity and encoder ports for the Bench 12 V DC Gearmotor.

use phoxal::capabilities::rotation::{EncoderServer, MotorServer};

#[phoxal::ports]
pub struct Ports {
    pub motor: MotorServer,
    pub encoder: EncoderServer,
}
