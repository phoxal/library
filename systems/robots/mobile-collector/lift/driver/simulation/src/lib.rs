#![no_std]
//! Sampled force control for the modeled collector lift.

use core::time::Duration;
use phoxal::{
    api::{Displacement, Error, Force},
    driver::Context,
    physical::{LinearActuation, LinearEncoder, Validity},
    simulation::Provider,
};
use phoxal_mobile_collector_lift::{MAX_TRAVEL_M, Ports};

const POSITION_GAIN: f64 = 450.;
const VELOCITY_GAIN: f64 = 26.;
const MAX_FORCE_N: f64 = 14.;
// Nominal weight of the moving assembly before loading a payload.
const GRAVITY_SUPPORT_N: f64 = 4.7;

pub struct Simulation {
    ports: Ports,
    previous_position: Option<(u64, Displacement)>,
    velocity_m_s: f64,
}

impl Provider for Simulation {
    type Ports = Ports;
    type Settings = ();

    fn new(ports: Ports, _: ()) -> Result<Self, Error> {
        Ok(Self {
            ports,
            previous_position: None,
            velocity_m_s: 0.,
        })
    }

    fn tick(&mut self, context: &mut Context<'_>) -> Result<(), Error> {
        let now_ns = context.now_ns();
        let sample = LinearEncoder::binding("lift").read(context);
        let (Validity::Fresh, Some(position)) = (sample.validity, sample.value) else {
            self.previous_position = None;
            self.velocity_m_s = 0.;
            return Ok(());
        };
        if sample.sampled_at_ns > now_ns || sample.valid_until_ns <= now_ns {
            return Ok(());
        }

        if let Some((previous_time, previous_position)) = self.previous_position {
            if sample.sampled_at_ns > previous_time {
                let elapsed = Duration::from_nanos(sample.sampled_at_ns - previous_time);
                self.velocity_m_s = (position.0 - previous_position.0) / elapsed.as_secs_f64();
            }
        }
        self.previous_position = Some((sample.sampled_at_ns, position));
        self.ports
            .position
            .publish_measurement(sample, |value| value)?;

        let Some(command) = self.ports.target.latest()? else {
            return Ok(());
        };
        let target = command.value.0;
        if !(0. ..=MAX_TRAVEL_M).contains(&target) {
            return Ok(());
        }
        let deadline = command
            .valid_until()
            .min(Duration::from_nanos(sample.valid_until_ns));
        if deadline > Duration::from_nanos(now_ns) {
            let force = POSITION_GAIN * (target - position.0) - VELOCITY_GAIN * self.velocity_m_s
                + GRAVITY_SUPPORT_N;
            LinearActuation::binding("lift").request_force_until(
                context,
                Force(force.clamp(-MAX_FORCE_N, MAX_FORCE_N)),
                deadline,
            )?;
        }
        Ok(())
    }
}
