use core::{
    f64::consts::{FRAC_PI_2, PI, TAU},
    time::Duration,
};
use phoxal::{
    api::{Angle, AngularVelocity, Displacement, Velocity},
    capabilities::{rotation::EncoderState, vacuum::GripState},
    port::Stamped,
};
use phoxal_depth_guided_drive::DriveStatus;
use phoxal_depth_obstacle::ObstacleState;
use phoxal_differential_api::{Drive, Odometry};

use super::{CollectionFailure, CollectionRequest, CollectionStatus};

const DRIVE_WINDOW: Duration = Duration::from_millis(1250);
const JOB_WINDOW: Duration = Duration::from_secs(12);
// The configured drive guard renews its brake for ten seconds after the obstacle.
const STOP_WINDOW: Duration = Duration::from_secs(9);
const ACTUATOR_LEASE: Duration = Duration::from_millis(45);
const FEEDBACK_GRACE: Duration = Duration::from_millis(90);
const SAMPLE_GAP: Duration = Duration::from_millis(40);
const DWELL: Duration = Duration::from_millis(70);
const STOP_DWELL: Duration = Duration::from_millis(100);
const OCCUPANCY_DWELL: Duration = Duration::from_millis(120);
const STOP_SETTLE: Duration = Duration::from_millis(225);
const APPROACH: Drive = Drive {
    forward: Velocity(0.25),
    yaw: AngularVelocity(0.),
};
const STOP: Drive = Drive {
    forward: Velocity(0.),
    yaw: AngularVelocity(0.),
};

// Measured frame and actuator positions for the authored collector assembly.
const HIGH: f64 = 0.038;
const PICKUP_HEIGHT: f64 = 0.;
const RELEASE_HEIGHT: f64 = 0.008;
const STOW: f64 = -0.55;
const PICKUP: f64 = FRAC_PI_2 - 0.7;
const TRAY: f64 = -0.60;
const LIFT_TOLERANCE: f64 = 0.0015;
const ANGLE_TOLERANCE: f64 = 0.035;
const MINIMUM_TRAVEL_HEIGHT: f64 = 0.030;
const TRAVEL_SHOULDER_TOLERANCE: f64 = 0.070;
const MAX_STATION_YAW: f64 = 0.035;
const MAX_STATION_OFFSET: f64 = 0.020;
const MAX_STOP_OVERRUN: f64 = 0.050;
const MAX_HOLD_DRIFT: f64 = 0.012;
const MAX_HOLD_YAW: f64 = 0.025;

#[derive(Clone, Copy)]
pub(crate) struct StationWindow {
    minimum: f64,
    maximum: f64,
}

impl StationWindow {
    pub(crate) fn new(minimum: f64, maximum: f64) -> Result<Self, &'static str> {
        if minimum > 0. && minimum < maximum && maximum.is_finite() {
            Ok(Self { minimum, maximum })
        } else {
            Err("The station travel window must be finite, positive and increasing")
        }
    }

    fn includes(self, start: Odometry, end: Odometry) -> bool {
        let x = end.x.0 - start.x.0;
        let y = end.y.0 - start.y.0;
        let cos = libm::cos(start.heading.0);
        let sin = libm::sin(start.heading.0);
        let along = x * cos + y * sin;
        let across = y * cos - x * sin;
        (self.minimum..=self.maximum).contains(&along)
            && across.abs() <= MAX_STATION_OFFSET
            && heading_difference(start, end) <= MAX_STATION_YAW
    }
}

fn heading_difference(first: Odometry, second: Odometry) -> f64 {
    let angle = ((second.heading.0 - first.heading.0) % TAU).abs();
    if angle > PI { TAU - angle } else { angle }
}

fn odometry_distance(first: Odometry, second: Odometry) -> f64 {
    libm::hypot(second.x.0 - first.x.0, second.y.0 - first.y.0)
}

fn stopped(odometry: Odometry) -> bool {
    odometry.forward.0.abs() <= 0.025 && odometry.yaw.0.abs() <= 0.08
}

#[derive(Default)]
pub(crate) struct Feedback {
    pub(crate) obstacle: Option<Stamped<ObstacleState>>,
    pub(crate) drive_status: Option<Stamped<DriveStatus>>,
    pub(crate) odometry: Option<Stamped<Odometry>>,
    pub(crate) shoulder: Option<Stamped<EncoderState>>,
    pub(crate) lift: Option<Stamped<Displacement>>,
    pub(crate) tray: Option<Stamped<bool>>,
    pub(crate) grip: Option<Stamped<GripState>>,
}

impl Feedback {
    pub(crate) fn current(self, now: Duration) -> Self {
        fn fresh<T>(sample: Option<Stamped<T>>, now: Duration) -> Option<Stamped<T>> {
            sample.filter(|sample| sample.remaining_validity(now).is_some())
        }
        Self {
            obstacle: fresh(self.obstacle, now),
            drive_status: fresh(self.drive_status, now),
            odometry: fresh(self.odometry, now).filter(|sample| {
                let state = sample.value;
                [
                    state.x.0,
                    state.y.0,
                    state.heading.0,
                    state.forward.0,
                    state.yaw.0,
                ]
                .into_iter()
                .all(f64::is_finite)
            }),
            shoulder: fresh(self.shoulder, now).filter(|sample| {
                sample.value.position.0.is_finite() && sample.value.velocity.0.is_finite()
            }),
            lift: fresh(self.lift, now).filter(|sample| sample.value.0.is_finite()),
            tray: fresh(self.tray, now),
            grip: fresh(self.grip, now),
        }
    }

    fn lift_at(&self, position: f64) -> bool {
        self.lift
            .as_ref()
            .is_some_and(|sample| (sample.value.0 - position).abs() <= LIFT_TOLERANCE)
    }

    fn shoulder_at(&self, position: f64) -> bool {
        self.shoulder.as_ref().is_some_and(|sample| {
            (sample.value.position.0 - position).abs() <= ANGLE_TOLERANCE
                && sample.value.velocity.0.abs() <= 0.25
        })
    }

    fn shoulder_within(&self, position: f64, tolerance: f64) -> bool {
        self.shoulder
            .as_ref()
            .is_some_and(|sample| (sample.value.position.0 - position).abs() <= tolerance)
    }

    fn clears_rim(&self) -> bool {
        self.lift
            .as_ref()
            .is_some_and(|sample| sample.value.0 >= MINIMUM_TRAVEL_HEIGHT)
    }

    fn grip(&self) -> Option<GripState> {
        self.grip.as_ref().map(|sample| sample.value)
    }

    fn tray(&self) -> Option<bool> {
        self.tray.as_ref().map(|sample| sample.value)
    }

    fn odometry(&self) -> Option<Odometry> {
        self.odometry.as_ref().map(|sample| sample.value)
    }

    fn arm(&self) -> bool {
        self.shoulder.is_some() && self.lift.is_some()
    }

    fn can_reset_after(&self, finished_at: Duration) -> bool {
        self.grip.as_ref().is_some_and(|sample| {
            sample.published_at > finished_at && sample.value == GripState::Released
        }) && self
            .tray
            .as_ref()
            .is_some_and(|sample| sample.published_at > finished_at && !sample.value)
            && self
                .odometry
                .as_ref()
                .is_some_and(|sample| sample.published_at > finished_at && stopped(sample.value))
    }
}

#[derive(Default)]
pub(crate) struct Actions {
    pub(crate) drive: Option<(Drive, Duration)>,
    pub(crate) lift: Option<(Displacement, Duration)>,
    pub(crate) shoulder: Option<(Angle, Duration)>,
    pub(crate) vacuum: Option<(bool, Duration)>,
}

pub(crate) struct Mission {
    station: StationWindow,
    job: Option<Job>,
    terminal: Option<(CollectionStatus, Duration)>,
}

impl Mission {
    pub(crate) fn new(station: StationWindow) -> Self {
        Self {
            station,
            job: None,
            terminal: None,
        }
    }

    pub(crate) fn status(&self) -> CollectionStatus {
        self.job
            .as_ref()
            .map(|job| job.phase.status())
            .or(self.terminal.map(|(status, _)| status))
            .unwrap_or(CollectionStatus::Idle)
    }

    pub(crate) fn step(
        &mut self,
        now: Duration,
        request: Option<CollectionRequest>,
        feedback: &Feedback,
    ) -> Actions {
        match request {
            Some(CollectionRequest::Start) if self.job.is_none() && self.terminal.is_none() => {
                self.job = Some(Job::new(now));
            }
            Some(CollectionRequest::Reset)
                if self
                    .terminal
                    .is_some_and(|(_, finished_at)| feedback.can_reset_after(finished_at)) =>
            {
                self.terminal = None;
            }
            _ => {}
        }
        let Some(job) = &mut self.job else {
            return Actions::default();
        };
        job.may_hold |= feedback.grip() == Some(GripState::Holding);
        let outcome = if request == Some(CollectionRequest::Abort) {
            Err(CollectionFailure::Aborted)
        } else {
            job.advance(now, feedback, self.station)
        };
        match outcome {
            Ok(Progress::Active(actions)) => actions,
            Ok(Progress::Delivered(actions)) => {
                self.job = None;
                self.terminal = Some((CollectionStatus::Delivered, now));
                actions
            }
            Err(failure) => {
                // Invalidate a still-active drive request. No new arm targets or intentional
                // venting are issued on failure, and existing actuator leases expire.
                let drive = job
                    .drive_until
                    .filter(|deadline| now < *deadline)
                    .map(|_| (STOP, ACTUATOR_LEASE));
                let needs_recovery = job.may_hold;
                self.job = None;
                let status = if needs_recovery {
                    CollectionStatus::RecoveryRequired(failure)
                } else {
                    CollectionStatus::Failed(failure)
                };
                self.terminal = Some((status, now));
                Actions {
                    drive,
                    ..Actions::default()
                }
            }
        }
    }
}

#[derive(Clone, Copy)]
enum Phase {
    Preflight,
    Raise,
    Stow,
    Clear,
    Drive { start: Odometry, admitted: bool },
    Settle { start: Odometry, at_stop: Odometry },
    Aim,
    Prime,
    Pick,
    Lift,
    Swing,
    Lower,
    Release,
    Confirm,
}

impl Phase {
    fn status(self) -> CollectionStatus {
        match self {
            Self::Preflight | Self::Raise | Self::Stow | Self::Clear => CollectionStatus::Preparing,
            Self::Drive { .. } => CollectionStatus::Driving,
            Self::Settle { .. } => CollectionStatus::Settling,
            Self::Aim | Self::Prime | Self::Pick => CollectionStatus::Picking,
            Self::Lift | Self::Swing => CollectionStatus::Transferring,
            Self::Lower | Self::Release | Self::Confirm => CollectionStatus::Releasing,
        }
    }

    fn limit(self) -> (Duration, CollectionFailure) {
        use CollectionFailure as Failure;
        let (ms, failure) = match self {
            Self::Preflight => (420, Failure::FeedbackUnavailable),
            Self::Raise => (1100, Failure::PositionNotReached),
            Self::Stow => (1600, Failure::PositionNotReached),
            Self::Clear => (350, Failure::FeedbackUnavailable),
            Self::Drive { .. } => (1250, Failure::StopNotObserved),
            Self::Settle { .. } => (650, Failure::BaseUnstable),
            Self::Aim => (2000, Failure::PositionNotReached),
            Self::Prime => (350, Failure::GripNotAcquired),
            Self::Pick => (1650, Failure::GripNotAcquired),
            Self::Lift => (1200, Failure::PositionNotReached),
            Self::Swing => (2200, Failure::PositionNotReached),
            Self::Lower => (1200, Failure::PositionNotReached),
            Self::Release | Self::Confirm => (1300, Failure::TrayUnconfirmed),
        };
        (Duration::from_millis(ms), failure)
    }

    fn before_release(self) -> bool {
        !matches!(self, Self::Release | Self::Confirm)
    }
}

enum Progress {
    Active(Actions),
    Delivered(Actions),
}

#[derive(Default)]
struct Dwell {
    since: Option<Duration>,
    last: Option<Duration>,
}

impl Dwell {
    fn confirm(&mut self, now: Duration, passes: bool, window: Duration) -> bool {
        if !passes || self.last.is_some_and(|time| now - time > SAMPLE_GAP) {
            self.since = None;
        }
        if !passes {
            return false;
        }
        self.last = Some(now);
        now - *self.since.get_or_insert(now) >= window
    }
}

struct Job {
    phase: Phase,
    entered: Duration,
    last_feedback: Duration,
    deadline: Duration,
    drive_until: Option<Duration>,
    brake_until: Option<Duration>,
    stationary_pose: Option<Odometry>,
    release_sent_at: Option<Duration>,
    may_hold: bool,
    dwell: Dwell,
}

impl Job {
    fn new(now: Duration) -> Self {
        Self {
            phase: Phase::Preflight,
            entered: now,
            last_feedback: now,
            deadline: now.saturating_add(JOB_WINDOW),
            drive_until: None,
            brake_until: None,
            stationary_pose: None,
            release_sent_at: None,
            may_hold: false,
            dwell: Dwell::default(),
        }
    }

    fn enter(&mut self, phase: Phase, now: Duration) {
        self.phase = phase;
        self.entered = now;
        self.last_feedback = now;
        self.dwell = Dwell::default();
    }

    fn advance(
        &mut self,
        now: Duration,
        feedback: &Feedback,
        station: StationWindow,
    ) -> Result<Progress, CollectionFailure> {
        use CollectionFailure as Failure;
        let (window, timeout_failure) = self.phase.limit();
        let phase_deadline = self.entered.saturating_add(window);
        let job_deadline = self.brake_until.unwrap_or(self.deadline).min(self.deadline);
        if now >= job_deadline {
            return Err(Failure::DeadlineElapsed);
        }
        if now >= phase_deadline {
            return Err(timeout_failure);
        }

        if (self.phase.before_release() || self.release_sent_at.is_none())
            && feedback.tray() == Some(true)
        {
            return Err(Failure::TrayOccupied);
        }
        if let (Some(anchor), Some(odometry)) = (self.stationary_pose, feedback.odometry())
            && (!stopped(odometry)
                || odometry_distance(anchor, odometry) > MAX_HOLD_DRIFT
                || heading_difference(anchor, odometry) > MAX_HOLD_YAW)
        {
            return Err(Failure::BaseUnstable);
        }
        let lease = ACTUATOR_LEASE.min(phase_deadline.min(job_deadline) - now);
        let mut actions = Actions::default();
        match self.phase {
            Phase::Preflight => {
                // A vacant tray and released cup are part of job admission.
                if feedback.tray() == Some(false)
                    && feedback.grip() == Some(GripState::Released)
                    && feedback.odometry().is_some_and(stopped)
                {
                    self.enter(Phase::Raise, now);
                }
            }
            Phase::Raise => {
                if self.ready(now, feedback.lift.is_some(), Failure::FeedbackUnavailable)? {
                    actions.lift = Some((Displacement(HIGH), lease));
                    if self.dwell.confirm(now, feedback.lift_at(HIGH), DWELL) {
                        self.enter(Phase::Stow, now);
                    }
                }
            }
            Phase::Stow => {
                if self.ready(now, feedback.arm(), Failure::FeedbackUnavailable)? {
                    actions.lift = Some((Displacement(HIGH), lease));
                    if feedback.lift_at(HIGH) {
                        actions.shoulder = Some((Angle(STOW), lease));
                    }
                    if self.dwell.confirm(
                        now,
                        feedback.lift_at(HIGH) && feedback.shoulder_at(STOW),
                        DWELL,
                    ) {
                        self.enter(Phase::Clear, now);
                    }
                }
            }
            Phase::Clear => {
                if let Some(Stamped {
                    value: ObstacleState::Near { .. },
                    ..
                }) = &feedback.obstacle
                {
                    return Err(Failure::RouteBlocked);
                }
                if feedback.arm() {
                    actions.lift = Some((Displacement(HIGH), lease));
                    if feedback.lift_at(HIGH) {
                        actions.shoulder = Some((Angle(STOW), lease));
                    }
                }
                if let Some(start) = feedback.odometry()
                    && stopped(start)
                    && feedback.lift_at(HIGH)
                    && feedback.shoulder_at(STOW)
                    && feedback.tray() == Some(false)
                    && let Some(Stamped {
                        value: ObstacleState::Clear { nearest },
                        ..
                    }) = &feedback.obstacle
                    && nearest.0.is_finite()
                    && nearest.0 > 0.
                {
                    // Exactly one nonzero request. Refreshing it could bypass the drive guard latch.
                    self.drive_until = Some(now.saturating_add(DRIVE_WINDOW));
                    actions.drive = Some((APPROACH, DRIVE_WINDOW.min(job_deadline - now)));
                    self.enter(
                        Phase::Drive {
                            start,
                            admitted: false,
                        },
                        now,
                    );
                }
            }
            Phase::Drive { start, admitted } => {
                if self.ready(
                    now,
                    feedback.arm()
                        && feedback.odometry.is_some()
                        && feedback.drive_status.is_some(),
                    Failure::FeedbackUnavailable,
                )? {
                    // Chassis acceleration disturbs encoder velocity without consuming
                    // the measured travelling clearance. Use the stow envelope in motion.
                    if !feedback.clears_rim()
                        || !feedback.shoulder_within(STOW, TRAVEL_SHOULDER_TOLERANCE)
                    {
                        return Err(Failure::PositionNotReached);
                    }
                    hold_arm(&mut actions, HIGH, STOW, lease);
                    // A previous or startup status cannot qualify this drive.
                    if let Some(status) = feedback
                        .drive_status
                        .as_ref()
                        .filter(|sample| sample.published_at > self.entered)
                    {
                        match status.value {
                            DriveStatus::Driving => {
                                self.phase = Phase::Drive {
                                    start,
                                    admitted: true,
                                }
                            }
                            DriveStatus::BlockedByObstacle => {
                                if !admitted {
                                    return Err(Failure::RouteBlocked);
                                }
                                if let Some(obstacle) = feedback.obstacle.as_ref()
                                    && obstacle.published_at >= self.entered
                                    && let ObstacleState::Near { nearest } = obstacle.value
                                    && nearest.0.is_finite()
                                    && nearest.0 > 0.
                                    && let Some(at_stop) = feedback.odometry()
                                {
                                    self.brake_until =
                                        Some(status.published_at.saturating_add(STOP_WINDOW));
                                    self.enter(Phase::Settle { start, at_stop }, now);
                                }
                            }
                            DriveStatus::DepthUnavailable
                            | DriveStatus::InvalidRequest
                            | DriveStatus::ReverseOutsideCoverage
                            | DriveStatus::TurnOutsideCoverage => {
                                return Err(Failure::DriveFault);
                            }
                            DriveStatus::Idle | DriveStatus::AwaitingNewRequest => {}
                        }
                    }
                }
            }
            Phase::Settle { start, at_stop } => {
                if self.ready(
                    now,
                    feedback.arm() && feedback.odometry.is_some(),
                    Failure::FeedbackUnavailable,
                )? {
                    hold_arm(&mut actions, HIGH, STOW, lease);
                    if let Some(pose) = feedback.odometry() {
                        let settled = now - self.entered >= STOP_SETTLE
                            && stopped(pose)
                            && feedback.lift_at(HIGH)
                            && feedback.shoulder_at(STOW);
                        if self.dwell.confirm(now, settled, STOP_DWELL) {
                            if odometry_distance(at_stop, pose) > MAX_STOP_OVERRUN {
                                return Err(Failure::BaseUnstable);
                            }
                            if !station.includes(start, pose) {
                                return Err(Failure::StationNotReached);
                            }
                            self.stationary_pose = Some(pose);
                            self.enter(Phase::Aim, now);
                        }
                    }
                }
            }
            Phase::Aim
            | Phase::Prime
            | Phase::Pick
            | Phase::Lift
            | Phase::Swing
            | Phase::Lower
            | Phase::Release
            | Phase::Confirm => {
                self.manipulate(now, feedback, lease, &mut actions)?;
                if matches!(self.phase, Phase::Confirm)
                    && actions.lift.is_some()
                    && let Some(released) = self.release_sent_at
                    && feedback.lift_at(HIGH)
                    && feedback.shoulder_at(TRAY)
                    && feedback.grip() == Some(GripState::Released)
                    && let Some(occupied) = &feedback.tray
                    && occupied.value
                    && occupied.published_at > released
                    && self.dwell.confirm(now, true, OCCUPANCY_DWELL)
                {
                    return Ok(Progress::Delivered(actions));
                }
            }
        }
        Ok(Progress::Active(actions))
    }

    fn ready(
        &mut self,
        now: Duration,
        has_feedback: bool,
        failure: CollectionFailure,
    ) -> Result<bool, CollectionFailure> {
        if has_feedback {
            self.last_feedback = now;
        } else if now - self.last_feedback >= FEEDBACK_GRACE {
            return Err(failure);
        }
        Ok(has_feedback)
    }

    fn manipulate(
        &mut self,
        now: Duration,
        feedback: &Feedback,
        lease: Duration,
        actions: &mut Actions,
    ) -> Result<(), CollectionFailure> {
        use CollectionFailure as Failure;
        let tray_confirmation =
            matches!(self.phase, Phase::Lower | Phase::Release | Phase::Confirm);
        let ready = feedback.arm()
            && feedback.odometry.is_some()
            && feedback.grip.is_some()
            && (!tray_confirmation || feedback.tray.is_some());
        if !self.ready(now, ready, Failure::FeedbackUnavailable)? {
            return Ok(());
        }
        // A missing input stops vacuum renewal. Let that outage determine the outcome
        // if the cup releases as a result of the command expiring.
        if matches!(self.phase, Phase::Lift | Phase::Swing | Phase::Lower)
            && feedback.grip() != Some(GripState::Holding)
        {
            return Err(Failure::GripLost);
        }
        match self.phase {
            Phase::Aim | Phase::Prime => {
                actions.lift = Some((Displacement(HIGH), lease));
                if !feedback.lift_at(HIGH) {
                    return Ok(());
                }
                actions.shoulder = Some((Angle(PICKUP), lease));
                if matches!(self.phase, Phase::Aim) {
                    if self.dwell.confirm(now, feedback.shoulder_at(PICKUP), DWELL) {
                        self.enter(Phase::Prime, now);
                    }
                } else {
                    if feedback.grip() == Some(GripState::Holding) {
                        return Err(Failure::GripNotAcquired);
                    }
                    if feedback.shoulder_at(PICKUP) {
                        actions.vacuum = Some((true, lease));
                    }
                    if self.dwell.confirm(
                        now,
                        feedback.shoulder_at(PICKUP)
                            && feedback.grip() == Some(GripState::Engaging),
                        DWELL,
                    ) {
                        self.enter(Phase::Pick, now);
                    }
                }
            }
            Phase::Pick => {
                if !feedback.shoulder_within(PICKUP, TRAVEL_SHOULDER_TOLERANCE)
                    || feedback.grip() == Some(GripState::Failed)
                {
                    return Err(Failure::GripNotAcquired);
                }
                hold_arm(actions, PICKUP_HEIGHT, PICKUP, lease);
                actions.vacuum = Some((true, lease));
                if self
                    .dwell
                    .confirm(now, feedback.grip() == Some(GripState::Holding), DWELL)
                {
                    self.enter(Phase::Lift, now);
                }
            }
            Phase::Lift => {
                hold_arm(actions, HIGH, PICKUP, lease);
                actions.vacuum = Some((true, lease));
                if self.dwell.confirm(now, feedback.lift_at(HIGH), DWELL) {
                    self.enter(Phase::Swing, now);
                }
            }
            Phase::Swing => {
                actions.lift = Some((Displacement(HIGH), lease));
                actions.vacuum = Some((true, lease));
                if feedback.clears_rim() {
                    actions.shoulder = Some((Angle(TRAY), lease));
                }
                if self.dwell.confirm(
                    now,
                    feedback.lift_at(HIGH) && feedback.shoulder_at(TRAY),
                    DWELL,
                ) {
                    self.enter(Phase::Lower, now);
                }
            }
            Phase::Lower => {
                if !feedback.shoulder_within(TRAY, ANGLE_TOLERANCE) {
                    return Err(Failure::PositionNotReached);
                }
                hold_arm(actions, RELEASE_HEIGHT, TRAY, lease);
                actions.vacuum = Some((true, lease));
                if self
                    .dwell
                    .confirm(now, feedback.lift_at(RELEASE_HEIGHT), DWELL)
                {
                    self.enter(Phase::Release, now);
                }
            }
            Phase::Release => {
                if !feedback.shoulder_at(TRAY) || !feedback.lift_at(RELEASE_HEIGHT) {
                    return Err(Failure::PositionNotReached);
                }
                if self.release_sent_at.is_none() && feedback.grip() != Some(GripState::Holding) {
                    return Err(Failure::GripLost);
                }
                hold_arm(actions, RELEASE_HEIGHT, TRAY, lease);
                actions.vacuum = Some((false, lease));
                let sent = *self.release_sent_at.get_or_insert(now);
                if feedback.grip.as_ref().is_some_and(|sample| {
                    sample.value == GripState::Released && sample.published_at > sent
                }) {
                    self.may_hold = false;
                    self.enter(Phase::Confirm, now);
                }
            }
            Phase::Confirm => {
                if matches!(
                    feedback.grip(),
                    Some(GripState::Holding | GripState::Failed)
                ) {
                    return Err(Failure::TrayUnconfirmed);
                }
                hold_arm(actions, HIGH, TRAY, lease);
                actions.vacuum = Some((false, lease));
                if feedback.tray() == Some(false)
                    || !feedback.lift_at(HIGH)
                    || !feedback.shoulder_at(TRAY)
                    || feedback.grip() != Some(GripState::Released)
                {
                    self.dwell = Dwell::default();
                }
            }
            _ => unreachable!("drive phases do not call manipulate"),
        }
        Ok(())
    }
}

fn hold_arm(actions: &mut Actions, lift: f64, shoulder: f64, lease: Duration) {
    actions.lift = Some((Displacement(lift), lease));
    actions.shoulder = Some((Angle(shoulder), lease));
}

#[cfg(test)]
mod tests {
    use super::*;

    fn at(ms: u64) -> Duration {
        Duration::from_millis(ms)
    }

    fn sample<T>(value: T, ms: u64) -> Option<Stamped<T>> {
        Some(Stamped {
            value,
            published_at: at(ms),
            valid_until: Some(at(ms + 30)),
        })
    }

    fn pose(x: f64, forward: f64, ms: u64) -> Odometry {
        Odometry {
            x: Displacement(x),
            y: Displacement(0.),
            heading: Angle(0.),
            forward: Velocity(forward),
            yaw: AngularVelocity(0.),
            sampled_at_ns: ms * 1_000_000,
        }
    }

    fn feedback(ms: u64, angle: f64, lift: f64, grip: GripState) -> Feedback {
        Feedback {
            obstacle: sample(
                ObstacleState::Clear {
                    nearest: Displacement(0.62),
                },
                ms,
            ),
            drive_status: sample(DriveStatus::Idle, ms),
            odometry: sample(pose(0., 0., ms), ms),
            shoulder: sample(
                EncoderState {
                    position: Angle(angle),
                    velocity: AngularVelocity(0.),
                },
                ms,
            ),
            lift: sample(Displacement(lift), ms),
            tray: sample(false, ms),
            grip: sample(grip, ms),
        }
    }

    fn mission() -> Mission {
        Mission::new(StationWindow::new(0.110, 0.230).unwrap())
    }

    fn in_phase(phase: Phase, ms: u64) -> Mission {
        let mut mission = mission();
        let mut job = Job::new(at(ms));
        job.enter(phase, at(ms));
        mission.job = Some(job);
        mission
    }

    fn assert_idle_effects(actions: &Actions) {
        assert!(actions.drive.is_none());
        assert!(actions.shoulder.is_none());
        assert!(actions.lift.is_none());
        assert!(actions.vacuum.is_none());
    }

    #[test]
    fn vacant_tray_and_clear_route_are_required_before_drive() {
        let mut mission = mission();
        let mut input = feedback(0, 0., 0., GripState::Released);
        input.tray = sample(true, 0);
        assert_idle_effects(&mission.step(at(0), Some(CollectionRequest::Start), &input));
        assert_eq!(
            mission.status(),
            CollectionStatus::Failed(CollectionFailure::TrayOccupied)
        );

        let mut mission = in_phase(Phase::Clear, 0);
        let mut blocked = feedback(10, STOW, HIGH, GripState::Released);
        blocked.obstacle = sample(
            ObstacleState::Near {
                nearest: Displacement(0.25),
            },
            10,
        );
        assert_idle_effects(&mission.step(at(10), None, &blocked));
        assert_eq!(
            mission.status(),
            CollectionStatus::Failed(CollectionFailure::RouteBlocked)
        );
    }

    #[test]
    fn only_a_current_correlated_stop_can_admit_station_settle() {
        let mut mission = in_phase(Phase::Clear, 0);
        let clear = feedback(10, STOW, HIGH, GripState::Released);
        let (drive, lifetime) = mission.step(at(10), None, &clear).drive.unwrap();
        assert_eq!(drive.forward.0, APPROACH.forward.0);
        assert_eq!(lifetime, DRIVE_WINDOW);

        let mut moving = feedback(20, STOW, HIGH, GripState::Released);
        moving.drive_status = sample(DriveStatus::Driving, 20);
        assert!(mission.step(at(20), None, &moving).drive.is_none());
        let mut stopped = feedback(30, STOW, HIGH, GripState::Released);
        stopped.drive_status = sample(DriveStatus::BlockedByObstacle, 30);
        stopped.obstacle = sample(
            ObstacleState::Near {
                nearest: Displacement(0.42),
            },
            5,
        );
        assert!(mission.step(at(30), None, &stopped).drive.is_none());
        assert_eq!(mission.status(), CollectionStatus::Driving);

        stopped.obstacle = sample(
            ObstacleState::Near {
                nearest: Displacement(0.42),
            },
            40,
        );
        stopped.drive_status = sample(DriveStatus::BlockedByObstacle, 40);
        stopped.odometry = sample(pose(0.14, 0.1, 40), 40);
        assert!(mission.step(at(40), None, &stopped).drive.is_none());
        assert_eq!(mission.status(), CollectionStatus::Settling);
    }

    #[test]
    fn expiration_and_abort_do_not_start_a_replacement_drive() {
        let mut mission = in_phase(Phase::Clear, 0);
        let clear = feedback(10, STOW, HIGH, GripState::Released);
        assert!(mission.step(at(10), None, &clear).drive.is_some());
        assert_idle_effects(&mission.step(at(1260), None, &Feedback::default()));
        assert_eq!(
            mission.status(),
            CollectionStatus::Failed(CollectionFailure::StopNotObserved)
        );

        let mut mission = in_phase(Phase::Clear, 0);
        mission.step(at(10), None, &clear);
        let effects = mission.step(at(20), Some(CollectionRequest::Abort), &Feedback::default());
        let (drive, lifetime) = effects.drive.unwrap();
        assert_eq!(drive.forward.0, 0.);
        assert_eq!(lifetime, ACTUATOR_LEASE);
        assert!(effects.vacuum.is_none());
        assert_eq!(
            mission.status(),
            CollectionStatus::Failed(CollectionFailure::Aborted)
        );
    }

    #[test]
    fn a_settled_stop_before_the_station_does_not_authorize_pickup() {
        let mut mission = in_phase(
            Phase::Settle {
                start: pose(0., 0., 0),
                at_stop: pose(0.06, 0.1, 0),
            },
            0,
        );
        for ms in (230..=330).step_by(10) {
            let mut settled = feedback(ms, STOW, HIGH, GripState::Released);
            settled.odometry = sample(pose(0.065, 0., ms), ms);
            let actions = mission.step(at(ms), None, &settled);
            assert!(actions.drive.is_none() && actions.vacuum.is_none());
            assert!(!actions.shoulder.is_some_and(|(target, _)| target.0 != STOW));
        }
        assert_eq!(
            mission.status(),
            CollectionStatus::Failed(CollectionFailure::StationNotReached)
        );
    }

    #[test]
    fn missing_grip_and_uncertain_payload_have_distinct_terminal_failures() {
        let mut mission = in_phase(Phase::Pick, 0);
        let air = feedback(1650, PICKUP, PICKUP_HEIGHT, GripState::Engaging);
        assert_idle_effects(&mission.step(at(1650), None, &air));
        assert_eq!(
            mission.status(),
            CollectionStatus::Failed(CollectionFailure::GripNotAcquired)
        );

        let mut mission = in_phase(Phase::Swing, 0);
        let mut held = feedback(10, PICKUP, HIGH, GripState::Holding);
        assert!(mission.step(at(10), None, &held).vacuum.is_some());
        held.grip = sample(GripState::Failed, 20);
        let actions = mission.step(at(20), None, &held);
        assert_idle_effects(&actions);
        assert_eq!(
            mission.status(),
            CollectionStatus::RecoveryRequired(CollectionFailure::GripLost)
        );
    }

    #[test]
    fn missing_transfer_feedback_stops_actuator_renewal_before_recovery() {
        let interrupt: [fn(&mut Feedback); 4] = [
            |state| state.shoulder = None,
            |state| state.lift = None,
            |state| state.odometry = None,
            |state| state.grip = None,
        ];
        for disconnect in interrupt {
            let mut mission = in_phase(Phase::Swing, 0);
            let held = feedback(10, PICKUP, HIGH, GripState::Holding);
            let actions = mission.step(at(10), None, &held);
            assert!(actions.lift.is_some() && actions.shoulder.is_some());
            assert_eq!(actions.vacuum, Some((true, ACTUATOR_LEASE)));

            for ms in [20, 55, 99, 100] {
                let grip = if at(ms) < at(10) + ACTUATOR_LEASE {
                    GripState::Holding
                } else {
                    GripState::Released
                };
                let mut interrupted = feedback(ms, PICKUP, HIGH, grip);
                disconnect(&mut interrupted);
                assert_idle_effects(&mission.step(at(ms), None, &interrupted));
                if ms < 100 {
                    assert_eq!(mission.status(), CollectionStatus::Transferring);
                }
            }
            let recovery =
                CollectionStatus::RecoveryRequired(CollectionFailure::FeedbackUnavailable);
            assert_eq!(mission.status(), recovery);
            let restored = feedback(110, PICKUP, HIGH, GripState::Holding);
            assert_idle_effects(&mission.step(at(110), None, &restored));
            assert_eq!(mission.status(), recovery);
        }
    }

    #[test]
    fn resetting_after_feedback_loss_requires_new_confirmation() {
        let mut mission = in_phase(Phase::Swing, 0);
        let held = feedback(10, PICKUP, HIGH, GripState::Holding);
        assert!(mission.step(at(10), None, &held).vacuum.is_some());

        let mut unavailable = feedback(100, PICKUP, HIGH, GripState::Released);
        unavailable.grip = None;
        assert_idle_effects(&mission.step(at(100), None, &unavailable));
        let recovery = CollectionStatus::RecoveryRequired(CollectionFailure::FeedbackUnavailable);
        assert_eq!(mission.status(), recovery);

        let mut old_grip = feedback(101, PICKUP, HIGH, GripState::Released);
        old_grip.grip = sample(GripState::Released, 99);
        let mut old_tray = feedback(101, PICKUP, HIGH, GripState::Released);
        old_tray.tray = sample(false, 99);
        let mut old_odometry = feedback(101, PICKUP, HIGH, GripState::Released);
        old_odometry.odometry = sample(pose(0., 0., 99), 99);
        for stale in [old_grip, old_tray, old_odometry] {
            let current = stale.current(at(101));
            assert_idle_effects(&mission.step(at(101), Some(CollectionRequest::Reset), &current));
            assert_eq!(mission.status(), recovery);
        }

        let fresh = feedback(110, PICKUP, HIGH, GripState::Released);
        assert_idle_effects(&mission.step(at(110), Some(CollectionRequest::Start), &fresh));
        assert_eq!(mission.status(), recovery);
        assert_idle_effects(&mission.step(at(110), Some(CollectionRequest::Reset), &fresh));
        assert_eq!(mission.status(), CollectionStatus::Idle);
        assert_idle_effects(&mission.step(at(111), None, &fresh));
        assert_eq!(mission.status(), CollectionStatus::Idle);
        mission.step(at(112), Some(CollectionRequest::Start), &fresh);
        assert_eq!(mission.status(), CollectionStatus::Preparing);
    }

    #[test]
    fn occupied_tray_blocks_release_and_delivery_requires_fresh_occupancy() {
        let mut mission = in_phase(Phase::Release, 0);
        let mut held = feedback(10, TRAY, RELEASE_HEIGHT, GripState::Holding);
        held.tray = sample(true, 10);
        assert_idle_effects(&mission.step(at(10), None, &held));
        assert_eq!(
            mission.status(),
            CollectionStatus::RecoveryRequired(CollectionFailure::TrayOccupied)
        );

        let mut mission = in_phase(Phase::Confirm, 100);
        mission.job.as_mut().unwrap().release_sent_at = Some(at(100));
        for ms in (110..=240).step_by(10) {
            let mut released = feedback(ms, TRAY, HIGH, GripState::Released);
            released.tray = sample(true, 100);
            mission.step(at(ms), None, &released.current(at(ms)));
            if ms < 210 {
                assert_eq!(mission.status(), CollectionStatus::Releasing);
            }
        }
        assert_eq!(
            mission.status(),
            CollectionStatus::Failed(CollectionFailure::FeedbackUnavailable)
        );

        let mut mission = in_phase(Phase::Confirm, 100);
        mission.job.as_mut().unwrap().release_sent_at = Some(at(100));
        for ms in (110..=230).step_by(10) {
            let mut released = feedback(ms, TRAY, HIGH, GripState::Released);
            released.tray = sample(true, ms);
            mission.step(at(ms), None, &released);
        }
        assert_eq!(mission.status(), CollectionStatus::Delivered);
    }
}
