#![no_std]
//! Shared motion commands and target State for the UR5e Component.

use phoxal::{
    api::{Angle, AngularVelocity},
    port::{ContinuousCommandIn, StateOut},
};

#[phoxal::payload]
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ArmCommand {
    /// Jog the six joint axes in radians per second, up to ±0.3 on each axis.
    Jog {
        base: AngularVelocity,
        shoulder: AngularVelocity,
        elbow: AngularVelocity,
        wrist_pitch: AngularVelocity,
        wrist_roll: AngularVelocity,
        tool_roll: AngularVelocity,
    },
    /// Move towards six joint angles in radians, within ±2.75 on each axis.
    Pose {
        base: Angle,
        shoulder: Angle,
        elbow: Angle,
        wrist_pitch: Angle,
        wrist_roll: Angle,
        tool_roll: Angle,
    },
    /// Capture and hold the measured pose.
    Release,
}

#[phoxal::payload]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ArmTarget {
    /// Requested base jog rate. Zero when jogging authority is absent.
    pub base: AngularVelocity,
}

#[phoxal::ports]
pub struct Ports {
    pub motion: ContinuousCommandIn<ArmCommand>,
    pub target: StateOut<ArmTarget>,
}
