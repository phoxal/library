#![no_std]

use core::time::Duration;
use phoxal::{
    api::{Error, Torque},
    port::ContinuousCommandIn,
};

#[phoxal::ports]
pub struct Ports {
    pub effort: ContinuousCommandIn<Torque>,
}

/// Apply an admitted setpoint or release the actuator when no command remains.
pub fn update(
    ports: &mut Ports,
    apply: impl FnOnce(Option<(Torque, Duration)>) -> Result<(), Error>,
) -> Result<(), Error> {
    let target = ports
        .effort
        .latest()?
        .map(|command| (command.value, command.valid_until()));
    if target.is_some_and(|(torque, _)| !(-0.07845..=0.07845).contains(&torque.0)) {
        return Err(Error::OutOfRange);
    }
    apply(target)
}
