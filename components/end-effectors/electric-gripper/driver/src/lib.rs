#![no_std]
//! Public jaw travel command for the electric parallel-jaw gripper.

use phoxal::{api::Displacement, port::ContinuousCommandIn};

#[phoxal::payload]
#[derive(Clone, Copy)]
pub enum GripCommand {
    /// Close each jaw by the specified travel, from 0 to 0.035 metres.
    Close(Displacement),
    /// Return both jaws to zero travel.
    Release,
}

#[phoxal::ports]
pub struct Ports {
    pub grip: ContinuousCommandIn<GripCommand>,
}
