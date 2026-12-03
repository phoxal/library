#![no_std]
//! Measured load indication for the collector tray.

use phoxal::port::StateOut;

#[phoxal::ports]
pub struct Ports {
    /// Whether a supported load was detected on the tray floor at the sample time.
    pub occupied: StateOut<bool>,
}
