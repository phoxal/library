#![no_std]

use core::time::Duration;
use phoxal::{
    api::{AngularVelocity, Error, Seconds, Velocity},
    behavior::Context,
    port::{Command, CommandOut, ContinuousCommandIn, Stamped, StateIn, StateOut},
};
use phoxal_depth_obstacle::ObstacleState;
use phoxal_differential_api::Drive;

const MAX_DRIVE_VALIDITY: Duration = Duration::from_millis(30);
const STATUS_VALIDITY: Duration = Duration::from_millis(40);
const STOP: Drive = Drive {
    forward: Velocity(0.0),
    yaw: AngularVelocity(0.0),
};

#[phoxal::payload]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DriveStatus {
    Idle,
    Driving,
    BlockedByObstacle,
    DepthUnavailable,
    AwaitingNewRequest,
    InvalidRequest,
    ReverseOutsideCoverage,
    TurnOutsideCoverage,
}

impl DriveStatus {
    pub const fn description(self) -> &'static str {
        match self {
            Self::Idle => "No active drive request.",
            Self::Driving => "Straight drive staged.",
            Self::BlockedByObstacle => "Depth detected a nearby obstacle.",
            Self::DepthUnavailable => "Fresh depth is unavailable.",
            Self::AwaitingNewRequest => "Send a new forward drive request to resume.",
            Self::InvalidRequest => "Drive values must be finite.",
            Self::ReverseOutsideCoverage => "Reverse is outside front-camera coverage.",
            Self::TurnOutsideCoverage => "Turning is outside front-camera coverage.",
        }
    }
}

#[phoxal::settings]
pub struct Settings {
    /// Time to renew zero velocity after an active drive stops.
    #[setting(default = "0.35")]
    pub brake_hold: Seconds,
}

#[phoxal::ports]
pub struct Ports {
    pub request: ContinuousCommandIn<Drive>,
    pub obstacle: StateIn<ObstacleState>,
    pub drive: CommandOut<Drive>,
    pub status: StateOut<DriveStatus>,
}

pub struct DepthGuidedDrive {
    ports: Ports,
    motion: Motion,
    brake_hold: Duration,
    blocked_through: Option<Duration>,
}

enum Motion {
    Idle,
    Driving,
    Braking { until: Duration },
}

#[phoxal::behavior(ports = Ports, settings = Settings)]
impl DepthGuidedDrive {
    fn new(ports: Self::Ports, settings: Self::Settings) -> Result<Self, &'static str> {
        let brake_hold = Duration::try_from_secs_f64(settings.brake_hold.0)
            .ok()
            .filter(|hold| !hold.is_zero())
            .ok_or("The brake hold must be a positive finite duration.")?;
        Ok(Self {
            ports,
            motion: Motion::Idle,
            brake_hold,
            blocked_through: None,
        })
    }

    #[phoxal::step(hz = 100)]
    fn control(&mut self, context: &Context) -> Result<(), Error> {
        let now = context.now();
        let request = self.ports.request.latest()?;
        let obstacle = self.ports.obstacle.latest()?;
        let (drive, status) = self.admit(now, request, obstacle);
        if let Some((drive, validity)) = drive {
            self.ports.drive.set_for(drive, validity)?;
            self.motion = Motion::Driving;
        } else {
            self.brake(now)?;
        }
        self.ports.status.publish_for(status, STATUS_VALIDITY)
    }
}

impl DepthGuidedDrive {
    fn brake(&mut self, now: Duration) -> Result<(), Error> {
        let until = match self.motion {
            Motion::Idle => return Ok(()),
            Motion::Driving => now.saturating_add(self.brake_hold),
            Motion::Braking { until } => until,
        };
        let remaining = until.saturating_sub(now);
        if remaining.is_zero() {
            self.motion = Motion::Idle;
        } else {
            self.ports
                .drive
                .set_for(STOP, remaining.min(MAX_DRIVE_VALIDITY))?;
            self.motion = Motion::Braking { until };
        }
        Ok(())
    }

    fn admit(
        &mut self,
        now: Duration,
        request: Option<Command<Drive>>,
        obstacle: Option<Stamped<ObstacleState>>,
    ) -> (Option<(Drive, Duration)>, DriveStatus) {
        let Some(request) =
            request.filter(|request| request.published_at() <= now && now < request.valid_until())
        else {
            return (None, DriveStatus::Idle);
        };
        let drive = request.value;
        if drive.forward == STOP.forward && drive.yaw == STOP.yaw {
            return (None, DriveStatus::Idle);
        }
        let clearance = if !drive.forward.0.is_finite() || !drive.yaw.0.is_finite() {
            Err(DriveStatus::InvalidRequest)
        } else if drive.forward.0 < 0.0 {
            Err(DriveStatus::ReverseOutsideCoverage)
        } else if drive.yaw != STOP.yaw {
            Err(DriveStatus::TurnOutsideCoverage)
        } else {
            clear_for(now, obstacle)
        };
        let available = match clearance {
            Ok(available) => available,
            Err(status) => {
                let blocked = self.blocked_through.get_or_insert(request.published_at());
                *blocked = (*blocked).max(request.published_at());
                return (None, status);
            }
        };
        if self
            .blocked_through
            .is_some_and(|blocked| request.published_at() <= blocked)
        {
            return (None, DriveStatus::AwaitingNewRequest);
        }

        // This is a new bounded request derived from the two input lifetimes.
        let validity = (request.valid_until() - now)
            .min(available)
            .min(MAX_DRIVE_VALIDITY);
        (Some((drive, validity)), DriveStatus::Driving)
    }
}

fn clear_for(
    now: Duration,
    obstacle: Option<Stamped<ObstacleState>>,
) -> Result<Duration, DriveStatus> {
    let Some((sample, remaining)) =
        obstacle.and_then(|sample| Some((sample.value, sample.remaining_validity(now)?)))
    else {
        return Err(DriveStatus::DepthUnavailable);
    };
    match sample {
        ObstacleState::Clear { nearest } if nearest.0.is_finite() && nearest.0 > 0.0 => {
            Ok(remaining)
        }
        ObstacleState::Near { .. } => Err(DriveStatus::BlockedByObstacle),
        _ => Err(DriveStatus::DepthUnavailable),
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
    const MS: u64 = 1_000_000;
    const ADVANCE: &[u8] = br#"{"forward":0.25,"yaw":0.0}"#;
    const REVERSE: &[u8] = br#"{"forward":-0.25,"yaw":0.0}"#;
    const PIVOT: &[u8] = br#"{"forward":0.0,"yaw":0.25}"#;
    const ARC: &[u8] = br#"{"forward":0.25,"yaw":-0.25}"#;
    const HALT: &[u8] = br#"{"forward":0.0,"yaw":0.0}"#;
    const CLEAR: &[u8] = br#"{"Clear":{"nearest":0.80}}"#;
    const NEAR: &[u8] = br#"{"Near":{"nearest":0.45}}"#;

    #[derive(Default)]
    struct Wire {
        now: u64,
        request: Option<Packet>,
        obstacle: Option<Packet>,
        drive: Vec<Packet>,
        status: Vec<Vec<u8>>,
    }

    #[derive(Clone, Default)]
    struct PortsOnWire(Rc<RefCell<Wire>>);

    impl Bindings for PortsOnWire {
        fn receive(&self, path: &str, delivery: Delivery) -> Result<Option<Packet>, Error> {
            let wire = self.0.borrow();
            match (path, delivery) {
                ("request", Delivery::Continuous) => Ok(wire.request.clone()),
                ("obstacle", Delivery::State) => Ok(wire.obstacle.clone()),
                _ => Err(Error::Unavailable),
            }
        }

        fn send(
            &self,
            path: &str,
            delivery: Delivery,
            payload: Vec<u8>,
            lifetime: Lifetime,
        ) -> Result<(), Error> {
            let mut wire = self.0.borrow_mut();
            let stamp = lifetime.stamp(delivery, wire.now * MS, EPOCH)?;
            match (path, delivery) {
                ("drive", Delivery::Continuous) => wire.drive.push(Packet { payload, stamp }),
                ("status", Delivery::State) => wire.status.push(payload),
                _ => return Err(Error::Unavailable),
            }
            Ok(())
        }
    }

    fn packet(payload: &[u8], published: u64, expiry: u64) -> Packet {
        Packet {
            payload: payload.to_vec(),
            stamp: Stamp {
                epoch: EPOCH,
                published_at_ns: published * MS,
                valid_until_ns: Some(expiry * MS),
            },
        }
    }

    impl PortsOnWire {
        fn start(&self) -> DepthGuidedDrive {
            DepthGuidedDrive::new(
                Ports::bind_path("", self.clone()),
                Settings {
                    brake_hold: Seconds(0.35),
                },
            )
            .unwrap()
        }

        fn tick(&self, behavior: &mut DepthGuidedDrive, now: u64) {
            self.0.borrow_mut().now = now;
            behavior
                .control(&Context::at(Duration::from_millis(now)))
                .unwrap();
        }
    }

    #[test]
    fn an_obstacle_brakes_and_the_same_request_cannot_restart_motion() {
        let link = PortsOnWire::default();
        let mut behavior = link.start();
        link.0.borrow_mut().request = Some(packet(ADVANCE, 1, 150));
        link.0.borrow_mut().obstacle = Some(packet(CLEAR, 2, 27));
        link.tick(&mut behavior, 10);
        assert_eq!(link.0.borrow().drive[0].stamp.valid_until_ns, Some(27 * MS));

        link.0.borrow_mut().obstacle = Some(packet(NEAR, 18, 38));
        link.tick(&mut behavior, 20);
        assert_eq!(link.0.borrow().drive[1].payload, HALT);
        assert_eq!(link.0.borrow().status[1], br#""BlockedByObstacle""#);

        link.0.borrow_mut().obstacle = Some(packet(CLEAR, 29, 90));
        link.tick(&mut behavior, 30);
        assert_eq!(link.0.borrow().drive[2].payload, HALT);
        assert_eq!(link.0.borrow().status[2], br#""AwaitingNewRequest""#);

        link.0.borrow_mut().request = Some(packet(ADVANCE, 31, 47));
        link.tick(&mut behavior, 40);
        assert_eq!(link.0.borrow().drive[3].payload, ADVANCE);
        assert_eq!(link.0.borrow().drive[3].stamp.valid_until_ns, Some(47 * MS));

        link.tick(&mut behavior, 50);
        assert_eq!(link.0.borrow().drive[4].payload, HALT);
        assert_eq!(link.0.borrow().status[4], br#""Idle""#);
    }

    #[test]
    fn expired_depth_produces_a_stop_and_missing_depth_inhibits_start() {
        let link = PortsOnWire::default();
        let mut behavior = link.start();
        link.0.borrow_mut().request = Some(packet(ADVANCE, 1, 200));
        link.tick(&mut behavior, 10);
        assert!(link.0.borrow().drive.is_empty());
        assert_eq!(link.0.borrow().status[0], br#""DepthUnavailable""#);

        link.0.borrow_mut().request = Some(packet(ADVANCE, 11, 200));
        link.0.borrow_mut().obstacle = Some(packet(CLEAR, 15, 30));
        link.tick(&mut behavior, 20);
        assert_eq!(link.0.borrow().drive[0].stamp.valid_until_ns, Some(30 * MS));
        link.tick(&mut behavior, 30);
        assert_eq!(link.0.borrow().drive[1].payload, HALT);
        assert_eq!(link.0.borrow().status[2], br#""DepthUnavailable""#);

        link.tick(&mut behavior, 370);
        assert_eq!(link.0.borrow().drive[2].payload, HALT);
        assert_eq!(
            link.0.borrow().drive[2].stamp.valid_until_ns,
            Some(380 * MS)
        );
        link.tick(&mut behavior, 380);
        assert_eq!(link.0.borrow().drive.len(), 3);
    }

    #[test]
    fn clear_front_depth_holds_reverse_and_turns_and_brakes_an_active_drive() {
        let link = PortsOnWire::default();
        let mut behavior = link.start();
        link.0.borrow_mut().obstacle = Some(packet(CLEAR, 1, 200));
        link.0.borrow_mut().request = Some(packet(REVERSE, 2, 200));
        link.tick(&mut behavior, 10);
        assert!(link.0.borrow().drive.is_empty());
        assert_eq!(link.0.borrow().status[0], br#""ReverseOutsideCoverage""#);

        link.0.borrow_mut().request = Some(packet(PIVOT, 11, 200));
        link.tick(&mut behavior, 20);
        assert!(link.0.borrow().drive.is_empty());
        assert_eq!(link.0.borrow().status[1], br#""TurnOutsideCoverage""#);

        link.0.borrow_mut().request = Some(packet(ADVANCE, 21, 200));
        link.tick(&mut behavior, 30);
        assert_eq!(link.0.borrow().drive[0].payload, ADVANCE);

        link.0.borrow_mut().request = Some(packet(ARC, 31, 200));
        link.tick(&mut behavior, 40);
        assert_eq!(link.0.borrow().drive[1].payload, HALT);
        assert_eq!(link.0.borrow().status[3], br#""TurnOutsideCoverage""#);

        link.0.borrow_mut().request = Some(packet(ADVANCE, 21, 200));
        link.tick(&mut behavior, 50);
        assert_eq!(link.0.borrow().drive[2].payload, HALT);
        assert_eq!(link.0.borrow().status[4], br#""AwaitingNewRequest""#);

        link.0.borrow_mut().request = Some(packet(ADVANCE, 51, 200));
        link.tick(&mut behavior, 60);
        assert_eq!(link.0.borrow().drive[3].payload, ADVANCE);
        assert_eq!(link.0.borrow().status[5], br#""Driving""#);
    }
}
