#![no_std]

use core::time::Duration;
use phoxal::{
    api::Error,
    behavior::Context,
    capabilities::battery::BatteryClient,
    physical::BatteryState,
    port::{Stamped, StateOut},
};

const RESERVE_VALIDITY: Duration = Duration::from_millis(60);

#[phoxal::payload]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ReserveState {
    Normal,
    Reserve,
    Unavailable,
}

#[phoxal::settings]
pub struct Thresholds {
    /// Enter reserve below this charge fraction.
    pub enter_below: f64,
    /// Leave reserve at or above this charge fraction.
    pub recover_at: f64,
}

#[phoxal::ports]
pub struct Ports {
    pub battery: BatteryClient,
    pub reserve: StateOut<ReserveState>,
}

pub struct BatteryReserve {
    ports: Ports,
    thresholds: Thresholds,
    in_reserve: bool,
}

#[phoxal::behavior(ports = Ports, settings = Thresholds)]
impl BatteryReserve {
    fn new(ports: Self::Ports, thresholds: Self::Settings) -> Result<Self, &'static str> {
        if !(0.0..=1.0).contains(&thresholds.enter_below)
            || !(thresholds.enter_below..=1.0).contains(&thresholds.recover_at)
        {
            return Err("Battery thresholds need 0 <= enter_below <= recover_at <= 1");
        }
        Ok(Self {
            ports,
            thresholds,
            in_reserve: false,
        })
    }

    #[phoxal::on(battery.state)]
    fn update(&mut self, context: &Context) -> Result<(), Error> {
        let now = context.now();
        let Some(sample) = self.sample(now)? else {
            return Ok(());
        };
        let threshold = if self.in_reserve {
            self.thresholds.recover_at
        } else {
            self.thresholds.enter_below
        };
        self.in_reserve = sample.value.charge_fraction < threshold;
        let state = if self.in_reserve {
            ReserveState::Reserve
        } else {
            ReserveState::Normal
        };
        self.ports
            .reserve
            .publish_derived(state, &sample, now.saturating_add(RESERVE_VALIDITY))
    }

    #[phoxal::step(hz = 50)]
    fn report_missing(&mut self, context: &Context) -> Result<(), Error> {
        if self.sample(context.now())?.is_none() {
            self.ports
                .reserve
                .publish_for(ReserveState::Unavailable, RESERVE_VALIDITY)?;
        }
        Ok(())
    }
}

impl BatteryReserve {
    fn sample(&self, now: Duration) -> Result<Option<Stamped<BatteryState>>, Error> {
        Ok(self.ports.battery.state.latest()?.filter(|sample| {
            sample.remaining_validity(now).is_some()
                && (0.0..=1.0).contains(&sample.value.charge_fraction)
        }))
    }
}
