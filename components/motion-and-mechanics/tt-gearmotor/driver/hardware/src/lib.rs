#![no_std]

// The hardware Host supplies the actuator and releases it when the command expires.
pub use phoxal_tt_gearmotor::{Ports, update};
