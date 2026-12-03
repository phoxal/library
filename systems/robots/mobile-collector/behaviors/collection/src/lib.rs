#![no_std]

mod mission;

use core::time::Duration;
use phoxal::{
    api::{Angle, Displacement, Error},
    behavior::Context,
    capabilities::{
        rotation::EncoderState,
        vacuum::{SetVacuum, VacuumClient},
    },
    port::{CommandIn, CommandOut, StateIn, StateOut},
};
use phoxal_depth_guided_drive::DriveStatus;
use phoxal_depth_obstacle::ObstacleState;
use phoxal_differential_api::{Drive, Odometry};

use mission::{Feedback, Mission, StationWindow};

/// One admitted request to the collection sequence.
#[phoxal::payload]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CollectionRequest {
    Start,
    Abort,
    Reset,
}

/// Operator-facing progress for the current collection.
#[phoxal::payload]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CollectionStatus {
    Idle,
    Preparing,
    Driving,
    Settling,
    Picking,
    Transferring,
    Releasing,
    Delivered,
    Failed(CollectionFailure),
    /// Assume the cup may still be holding. No further motion or venting is requested.
    RecoveryRequired(CollectionFailure),
}

/// Why the sequence stopped before confirming delivery.
#[phoxal::payload]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CollectionFailure {
    RouteBlocked,
    StopNotObserved,
    DriveFault,
    StationNotReached,
    BaseUnstable,
    FeedbackUnavailable,
    PositionNotReached,
    GripNotAcquired,
    GripLost,
    TrayOccupied,
    TrayUnconfirmed,
    Aborted,
    DeadlineElapsed,
}

#[phoxal::settings]
pub struct Settings {
    /// Minimum forward odometry from the starting pose to the pickup station.
    #[setting(default = "0.110")]
    pub minimum_station_travel: Displacement,
    /// Maximum forward odometry from the starting pose to the pickup station.
    #[setting(default = "0.230")]
    pub maximum_station_travel: Displacement,
}

#[phoxal::ports]
pub struct Ports {
    pub request: CommandIn<CollectionRequest>,
    pub status: StateOut<CollectionStatus>,
    pub obstacle: StateIn<ObstacleState>,
    pub drive_status: StateIn<DriveStatus>,
    pub odometry: StateIn<Odometry>,
    pub shoulder_encoder: StateIn<EncoderState>,
    pub lift_position: StateIn<Displacement>,
    pub tray_occupied: StateIn<bool>,
    pub drive: CommandOut<Drive>,
    pub shoulder_target: CommandOut<Angle>,
    pub lift_target: CommandOut<Displacement>,
    pub vacuum: VacuumClient,
}

pub struct CollectionMission {
    ports: Ports,
    mission: Mission,
}

#[phoxal::behavior(ports = Ports, settings = Settings)]
impl CollectionMission {
    fn new(ports: Self::Ports, settings: Self::Settings) -> Result<Self, &'static str> {
        let station = StationWindow::new(
            settings.minimum_station_travel.0,
            settings.maximum_station_travel.0,
        )?;
        Ok(Self {
            ports,
            mission: Mission::new(station),
        })
    }

    #[phoxal::step(hz = 100)]
    fn sequence(&mut self, context: &Context) -> Result<(), Error> {
        let now = context.now();
        let request = self
            .ports
            .request
            .try_recv_command()?
            .filter(|request| request.published_at() <= now && now < request.valid_until())
            .map(|request| request.value);
        let feedback = Feedback {
            obstacle: self.ports.obstacle.latest()?,
            drive_status: self.ports.drive_status.latest()?,
            odometry: self.ports.odometry.latest()?,
            shoulder: self.ports.shoulder_encoder.latest()?,
            lift: self.ports.lift_position.latest()?,
            tray: self.ports.tray_occupied.latest()?,
            grip: self.ports.vacuum.grip.latest()?,
        }
        .current(now);
        let actions = self.mission.step(now, request, &feedback);
        if let Some((drive, validity)) = actions.drive {
            self.ports.drive.set_for(drive, validity)?;
        }
        if let Some((position, validity)) = actions.lift {
            self.ports.lift_target.set_for(position, validity)?;
        }
        if let Some((angle, validity)) = actions.shoulder {
            self.ports.shoulder_target.set_for(angle, validity)?;
        }
        if let Some((engaged, validity)) = actions.vacuum {
            self.ports
                .vacuum
                .set
                .set_for(SetVacuum { engaged }, validity)?;
        }
        self.ports
            .status
            .publish_for(self.mission.status(), Duration::from_millis(100))
    }
}
