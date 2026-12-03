#![no_std]

use core::time::Duration;
use phoxal::{
    api::Error,
    behavior::Context,
    capabilities::light::{LightClient, SetLight},
};

#[phoxal::ports]
pub struct Ports {
    pub light: LightClient,
}

pub struct BenchBlink {
    ports: Ports,
}

#[phoxal::behavior(ports = Ports)]
impl BenchBlink {
    fn new(ports: Self::Ports) -> Self {
        Self { ports }
    }

    #[phoxal::step(hz = 100)]
    fn blink(&mut self, context: &Context) -> Result<(), Error> {
        let on = context.now().as_secs().is_multiple_of(2);
        self.ports
            .light
            .set
            .set_for(SetLight { on, effect_ms: 60 }, Duration::from_millis(60))
    }
}
