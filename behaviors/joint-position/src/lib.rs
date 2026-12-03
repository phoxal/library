#![no_std]

use core::{f64::consts::PI, time::Duration};
use phoxal::{
    api::{Angle, AngularVelocity, Error},
    behavior::Context,
    capabilities::rotation::{EncoderClient, MotorClient, SetVelocity},
    port::ContinuousCommandIn,
};

const VELOCITY_VALIDITY: Duration = Duration::from_millis(20);

#[phoxal::settings]
pub struct Settings {
    /// Proportional gain, in inverse seconds.
    pub gain_per_s: f64,
    /// Maximum commanded speed, in radians per second.
    pub maximum_speed: AngularVelocity,
    /// Lowest admitted target and Encoder position, in radians.
    pub minimum_position: Angle,
    /// Highest admitted target and Encoder position, in radians.
    pub maximum_position: Angle,
    /// Maximum Encoder age, measured from capture.
    pub maximum_feedback_age_ns: u64,
}

#[phoxal::ports]
pub struct Ports {
    pub target: ContinuousCommandIn<Angle>,
    pub encoder: EncoderClient,
    pub motor: MotorClient,
}

pub struct JointPosition {
    ports: Ports,
    settings: Settings,
}

#[phoxal::behavior(ports = Ports, settings = Settings)]
impl JointPosition {
    fn new(ports: Self::Ports, settings: Self::Settings) -> Result<Self, &'static str> {
        if !settings.gain_per_s.is_finite() || settings.gain_per_s <= 0.0 {
            return Err("Joint position gain must be finite and positive");
        }
        if !settings.maximum_speed.0.is_finite() || settings.maximum_speed.0 <= 0.0 {
            return Err("Joint position maximum speed must be finite and positive");
        }
        let minimum = settings.minimum_position.0;
        let maximum = settings.maximum_position.0;
        if !(-PI < minimum && minimum < maximum && maximum < PI) {
            return Err("Joint position limits must satisfy -pi < minimum < maximum < pi");
        }
        if settings.maximum_feedback_age_ns == 0 {
            return Err("Joint position maximum Encoder age must be positive");
        }
        Ok(Self { ports, settings })
    }

    #[phoxal::on(encoder.state)]
    fn control(&mut self, context: &Context) -> Result<(), Error> {
        let Some(target) = self.ports.target.latest()? else {
            return Ok(());
        };
        let Some(sample) = self.ports.encoder.state.latest()? else {
            return Ok(());
        };
        let travel = self.settings.minimum_position.0..=self.settings.maximum_position.0;
        if !travel.contains(&target.value.0) || !travel.contains(&sample.value.position.0) {
            return Ok(());
        }

        // This is a new velocity request, bounded by both inputs to the calculation.
        let now = context.now();
        let Some(feedback_validity) = sample.remaining_validity(now) else {
            return Ok(());
        };
        let remaining_feedback = sample
            .published_at
            .saturating_add(Duration::from_nanos(self.settings.maximum_feedback_age_ns))
            .saturating_sub(now);
        let validity = target
            .valid_until()
            .saturating_sub(now)
            .min(feedback_validity)
            .min(remaining_feedback)
            .min(VELOCITY_VALIDITY);
        if validity.is_zero() {
            return Ok(());
        }

        let maximum_speed = self.settings.maximum_speed.0;
        let velocity = ((target.value.0 - sample.value.position.0) * self.settings.gain_per_s)
            .clamp(-maximum_speed, maximum_speed);
        self.ports.motor.velocity.set_for(
            SetVelocity {
                velocity: AngularVelocity(velocity),
            },
            validity,
        )
    }
}

#[cfg(test)]
mod tests {
    extern crate alloc;

    use alloc::{rc::Rc, vec::Vec};
    use core::cell::RefCell;

    use phoxal::port::{Bind, Bindings, Delivery, Epoch, Lifetime, Packet, Stamp};

    use super::*;

    const EPOCH: Epoch = Epoch {
        run: 1,
        host: Some(1),
    };
    const CALLBACK_NS: u64 = 20_000_000;
    const FEEDBACK_DEADLINE_NS: u64 = 23_000_000;

    #[derive(Clone, Default)]
    struct Links {
        commands: Rc<RefCell<Vec<Stamp>>>,
    }

    impl Bindings for Links {
        fn receive(&self, path: &str, delivery: Delivery) -> Result<Option<Packet>, Error> {
            let (payload, sampled_at_ns, valid_until_ns) = match (path, delivery) {
                ("target", Delivery::Continuous) => (&b"0.75"[..], 10_000_000, 75_000_000),
                ("encoder.state", Delivery::State) => (
                    &br#"{"position":0.0,"velocity":0.0}"#[..],
                    16_000_000,
                    FEEDBACK_DEADLINE_NS,
                ),
                _ => return Err(Error::Unavailable),
            };
            Ok(Some(Packet {
                payload: payload.to_vec(),
                stamp: Stamp {
                    epoch: EPOCH,
                    published_at_ns: sampled_at_ns,
                    valid_until_ns: Some(valid_until_ns),
                },
            }))
        }

        fn send(
            &self,
            path: &str,
            delivery: Delivery,
            _: Vec<u8>,
            lifetime: Lifetime,
        ) -> Result<(), Error> {
            assert_eq!(path, "motor.velocity");
            assert_eq!(delivery, Delivery::Continuous);
            self.commands
                .borrow_mut()
                .push(lifetime.stamp(delivery, CALLBACK_NS, EPOCH)?);
            Ok(())
        }
    }

    #[test]
    fn velocity_expires_at_the_encoder_deadline_even_while_the_target_is_valid() {
        let links = Links::default();
        let mut controller = JointPosition::new(
            Ports::bind_path("", links.clone()),
            Settings {
                gain_per_s: 4.0,
                maximum_speed: AngularVelocity(6.0),
                minimum_position: Angle(-1.0),
                maximum_position: Angle(1.0),
                maximum_feedback_age_ns: 18_000_000,
            },
        )
        .unwrap();
        controller
            .control(&Context::at(Duration::from_nanos(CALLBACK_NS)))
            .unwrap();
        assert_eq!(
            links.commands.borrow()[0].valid_until_ns,
            Some(FEEDBACK_DEADLINE_NS),
        );
        controller
            .control(&Context::at(Duration::from_nanos(FEEDBACK_DEADLINE_NS)))
            .unwrap();
        assert_eq!(links.commands.borrow().len(), 1);
    }
}
