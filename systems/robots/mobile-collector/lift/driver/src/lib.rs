#![no_std]
//! Typed position control and feedback for the collector's vertical lift.

use phoxal::{
    api::Displacement,
    port::{ContinuousCommandIn, StateOut},
};

/// Upper travel from the lift's lowered mechanical stop, in metres.
pub const MAX_TRAVEL_M: f64 = 0.045;

#[phoxal::ports]
pub struct Ports {
    /// Continuous target height from the lowered stop, between zero and 45 mm.
    pub target: ContinuousCommandIn<Displacement>,
    /// Measured height above the lowered stop, with the original encoder lifetime.
    pub position: StateOut<Displacement>,
}
