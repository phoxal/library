#![no_std]

extern crate alloc;

use core::time::Duration;
use phoxal::{
    api::Error,
    capabilities::vacuum::GripState,
    port::{CommandOut, Stamped, StateIn},
    scenario::{Body, BodyTruth, Context, ScenarioContext},
};
use phoxal_collector_collection::{CollectionFailure, CollectionRequest, CollectionStatus};
use phoxal_depth_guided_drive::DriveStatus;
use phoxal_depth_obstacle::ObstacleState;

const PUCK_RADIUS_M: f64 = 0.028;
const PUCK_HALF_HEIGHT_M: f64 = 0.008;
const RIM_HALF_HEIGHT_M: f64 = 0.0075;
const TRAY_HALF_SPAN_M: [f64; 2] = [0.036, 0.043];
const X: [f64; 3] = [1., 0., 0.];
const Y: [f64; 3] = [0., 1., 0.];
const Z: [f64; 3] = [0., 0., 1.];
const MINIMUM_TIRE_LOAD_N: f64 = 0.1;
const MAXIMUM_UNLOADED_TIME: Duration = Duration::from_millis(25);
const MAXIMUM_LOADED_TILT_DEG: f64 = 2.;

#[phoxal::ports]
pub struct Ports {
    pub collect: CommandOut<CollectionRequest>,
    pub status: StateIn<CollectionStatus>,
    pub drive_status: StateIn<DriveStatus>,
    pub obstacle: StateIn<ObstacleState>,
    pub vacuum_grip: StateIn<GripState>,
}

struct Rig {
    chassis: Body,
    carriage: Body,
    cup: Body,
    puck: Body,
    floor: Body,
    rim: Body,
    fixtures: [Body; 3],
    collision_candidates: [Body; 8],
    wheels: [Body; 3],
}

struct Sample {
    time: Duration,
    chassis: BodyTruth,
    carriage: BodyTruth,
    puck: BodyTruth,
    floor: BodyTruth,
    rim: BodyTruth,
    cup_contact: bool,
    floor_contact: bool,
    fixture_contact: bool,
    tray_contact_before_release: bool,
    wheels: [BodyTruth; 3],
}

impl Rig {
    fn bind() -> Result<Self, Error> {
        let chassis = world::body(&["robot", "frame"], "chassis")?;
        let carriage = world::body(&["robot", "lift"], "carriage")?;
        let cup = world::body(&["robot", "arm", "tool"], "tool")?;
        let left_wheel = world::body(&["robot", "left_drive"], "wheel")?;
        let right_wheel = world::body(&["robot", "right_drive"], "wheel")?;
        let caster_wheel = world::body(&["robot", "rear_caster"], "wheel")?;
        Ok(Self {
            chassis,
            carriage,
            cup,
            puck: world::body(&["payload"], "puck")?,
            floor: world::body(&["robot", "tray"], "floor")?,
            rim: world::body(&["robot", "tray"], "left")?,
            fixtures: [
                world::body(&["station"], "pad")?,
                world::body(&["station"], "stand")?,
                world::body(&["barrier"], "panel")?,
            ],
            collision_candidates: [
                chassis,
                carriage,
                cup,
                world::body(&["robot", "arm", "link"], "bar")?,
                world::body(&["robot", "arm", "shoulder"], "housing")?,
                left_wheel,
                right_wheel,
                caster_wheel,
            ],
            wheels: [left_wheel, right_wheel, caster_wheel],
        })
    }

    fn observe(&self, boundary: &mut Context) -> Result<Option<Sample>, Error> {
        let mut fixture_contact = false;
        let mut all_observed = true;
        for body in self.collision_candidates {
            for fixture in self.fixtures {
                match boundary.touching(body, fixture)? {
                    Some(touching) => fixture_contact |= touching,
                    None => all_observed = false,
                }
            }
        }
        let (
            Some(chassis),
            Some(carriage),
            Some(puck),
            Some(floor),
            Some(rim),
            Some(cup_contact),
            Some(floor_contact),
            Some(rim_contact),
            [Some(left_wheel), Some(right_wheel), Some(caster_wheel)],
        ) = (
            boundary.body(self.chassis)?,
            boundary.body(self.carriage)?,
            boundary.body(self.puck)?,
            boundary.body(self.floor)?,
            boundary.body(self.rim)?,
            boundary.touching(self.cup, self.puck)?,
            boundary.touching(self.floor, self.puck)?,
            boundary.touching(self.rim, self.puck)?,
            [
                boundary.body(self.wheels[0])?,
                boundary.body(self.wheels[1])?,
                boundary.body(self.wheels[2])?,
            ],
        )
        else {
            return Ok(None);
        };
        Ok(all_observed.then_some(Sample {
            time: Duration::from_nanos(boundary.now_ns()),
            chassis,
            carriage,
            puck,
            floor,
            rim,
            cup_contact,
            floor_contact,
            fixture_contact,
            tray_contact_before_release: floor_contact || rim_contact,
            wheels: [left_wheel, right_wheel, caster_wheel],
        }))
    }
}

impl Sample {
    fn carriage_height(&self) -> f64 {
        dot(
            difference(self.carriage.position_m, self.chassis.position_m),
            rotate(self.chassis.rotation_xyzw, Z),
        )
    }

    fn puck_projection(&self, axis: [f64; 3]) -> f64 {
        let puck_axis = rotate(self.puck.rotation_xyzw, Z);
        let alignment = dot(puck_axis, axis).abs().min(1.);
        alignment * PUCK_HALF_HEIGHT_M + libm::sqrt(1. - alignment * alignment) * PUCK_RADIUS_M
    }

    fn tray_offset(&self) -> [f64; 2] {
        let centre = difference(self.puck.position_m, self.floor.position_m);
        [X, Y].map(|axis| dot(centre, rotate(self.floor.rotation_xyzw, axis)))
    }

    fn puck_is_inside_tray(&self) -> bool {
        [X, Y]
            .into_iter()
            .zip(self.tray_offset())
            .zip(TRAY_HALF_SPAN_M)
            .all(|((axis, offset), limit)| {
                let direction = rotate(self.floor.rotation_xyzw, axis);
                offset.abs() + self.puck_projection(direction) < limit
            })
    }

    fn rim_clearance(&self) -> f64 {
        let normal = rotate(self.rim.rotation_xyzw, Z);
        dot(
            difference(self.puck.position_m, self.rim.position_m),
            normal,
        ) - self.puck_projection(normal)
            - RIM_HALF_HEIGHT_M
    }

    fn puck_has_settled(&self) -> bool {
        self.floor_contact
            && self.puck_is_inside_tray()
            && !self.cup_contact
            && magnitude(self.puck.linear_velocity_m_s) <= 0.01
            && magnitude(self.puck.angular_velocity_rad_s) <= 0.15
    }
}

struct GuardedStop {
    at: Duration,
    forward_m: f64,
    depth_m: f64,
}

#[derive(Default)]
struct Evidence {
    status: Option<CollectionStatus>,
    terminal: Option<(CollectionStatus, Duration)>,
    drove: bool,
    nearest_stop: Option<GuardedStop>,
    began_pickup: Option<(Duration, BodyTruth)>,
    reached_transfer: bool,
    reached_release: bool,
    fixture_contact: bool,
    max_travel_m: f64,
    lowest_travel_lift_m: Option<f64>,
    base: StationaryBase,
    loaded_support: LoadedSupport,
    grip: GripEvidence,
    floor_settled_since: Option<Duration>,
}

#[derive(Default)]
struct GripEvidence {
    engaged_in_air: bool,
    first_contact: Option<Duration>,
    first_hold: Option<Duration>,
    released_over_tray: Option<bool>,
    lost_grip: bool,
    premature_tray_contact: bool,
    max_lift_m: f64,
    sideways_m: f64,
    minimum_clearance_m: Option<f64>,
}

#[derive(Default)]
struct StationaryBase {
    drift_m: f64,
    speed_m_s: f64,
    yaw_rad: f64,
}

#[derive(Default)]
struct LoadedSupport {
    duration: Duration,
    tilt_deg: f64,
    unloaded_since: [Option<Duration>; 3],
    longest_unloaded: [Duration; 3],
}

impl LoadedSupport {
    fn record(&mut self, began: Duration, sample: &Sample) {
        self.duration = sample.time - began;
        let [x, y, z] = rotate(sample.chassis.rotation_xyzw, Z);
        self.tilt_deg = self
            .tilt_deg
            .max(libm::atan2(libm::hypot(x, y), z).to_degrees());
        for (index, wheel) in sample.wheels.iter().enumerate() {
            if wheel
                .contact_normal_force_n
                .is_some_and(|force| force >= MINIMUM_TIRE_LOAD_N)
            {
                self.unloaded_since[index] = None;
            } else {
                let since = self.unloaded_since[index].get_or_insert(sample.time);
                self.longest_unloaded[index] =
                    self.longest_unloaded[index].max(sample.time - *since);
            }
        }
    }

    fn report(&self, ctx: &ScenarioContext, rig: &Rig) -> Result<(), Error> {
        let [left, right, caster] = self.longest_unloaded.map(|duration| duration.as_millis());
        ctx.check_with_bodies(
            "All three wheels support the rover during the loaded transfer",
            self.duration >= MAXIMUM_UNLOADED_TIME
                && self.tilt_deg <= MAXIMUM_LOADED_TILT_DEG
                && self
                    .longest_unloaded
                    .iter()
                    .all(|duration| *duration <= MAXIMUM_UNLOADED_TIME),
            &alloc::format!(
                "Puck held for {:.2} s. Peak tilt {:.2}°. Longest unload: left {left} ms, right {right} ms, caster {caster} ms.",
                self.duration.as_secs_f64(),
                self.tilt_deg
            ),
            &[rig.chassis, rig.wheels[0], rig.wheels[1], rig.wheels[2]],
        )
    }
}

impl StationaryBase {
    fn record(&mut self, began: BodyTruth, current: BodyTruth) {
        self.drift_m = self
            .drift_m
            .max(magnitude(difference(current.position_m, began.position_m)));
        self.speed_m_s = self.speed_m_s.max(magnitude(current.linear_velocity_m_s));
        let [base_x, base_y, _] = rotate(began.rotation_xyzw, X);
        let [x, y, _] = rotate(current.rotation_xyzw, X);
        self.yaw_rad = self
            .yaw_rad
            .max(libm::atan2(base_x * y - base_y * x, base_x * x + base_y * y).abs());
    }

    fn report(
        &self,
        ctx: &ScenarioContext,
        chassis: Body,
        fixture_contact: bool,
    ) -> Result<(), Error> {
        ctx.check_with_bodies(
            "The chassis holds position through pickup and delivery",
            self.drift_m <= 0.012
                && self.speed_m_s <= 0.025
                && self.yaw_rad <= 0.025
                && !fixture_contact,
            &alloc::format!(
                "Peak drift {:.1} mm. Peak speed {:.1} mm/s. Heading changed {:.2}°. Fixture contact: {}.",
                mm(self.drift_m),
                mm(self.speed_m_s),
                self.yaw_rad.to_degrees(),
                yes_no(fixture_contact)
            ),
            &[chassis],
        )
    }
}

impl Evidence {
    fn record(
        &mut self,
        initial: &Sample,
        sample: &Sample,
        boundary: &mut Context,
    ) -> Result<(), Error> {
        let ports = world::ports(boundary);
        if let Some(status) = fresh(ports.status.latest()?, sample.time) {
            self.status = Some(status);
            if matches!(
                status,
                CollectionStatus::Delivered
                    | CollectionStatus::Failed(_)
                    | CollectionStatus::RecoveryRequired(_)
            ) {
                self.terminal.get_or_insert((status, sample.time));
            }
            if status == CollectionStatus::Picking {
                self.began_pickup
                    .get_or_insert((sample.time, sample.chassis));
            }
            self.reached_transfer |= status == CollectionStatus::Transferring;
            self.reached_release |= status == CollectionStatus::Releasing;
        }
        self.fixture_contact |= sample.fixture_contact;
        self.max_travel_m = self.max_travel_m.max(magnitude(difference(
            sample.chassis.position_m,
            initial.chassis.position_m,
        )));

        let drive = fresh(ports.drive_status.latest()?, sample.time);
        let depth = fresh(ports.obstacle.latest()?, sample.time);
        if drive == Some(DriveStatus::Driving) {
            self.drove = true;
            let lift = sample.carriage_height() - initial.carriage_height();
            self.lowest_travel_lift_m =
                Some(self.lowest_travel_lift_m.map_or(lift, |low| low.min(lift)));
        }
        if self.drove
            && drive == Some(DriveStatus::BlockedByObstacle)
            && let Some(ObstacleState::Near { nearest }) = depth
        {
            self.nearest_stop.get_or_insert(GuardedStop {
                at: sample.time,
                forward_m: sample.chassis.position_m[0],
                depth_m: nearest.0,
            });
        }
        if let Some((_, began)) = self.began_pickup {
            self.base.record(began, sample.chassis);
        }
        self.grip.record(
            initial.puck,
            sample,
            fresh(ports.vacuum_grip.latest()?, sample.time),
        );
        if let Some(began) = self.grip.first_hold
            && self.grip.released_over_tray.is_none()
        {
            self.loaded_support.record(began, sample);
        }
        if sample.puck_has_settled() {
            self.floor_settled_since.get_or_insert(sample.time);
        } else {
            self.floor_settled_since = None;
        }
        Ok(())
    }

    fn finished(&self, now: Duration) -> bool {
        match self.terminal {
            Some((CollectionStatus::Delivered, at)) => {
                self.floor_settled_since
                    .is_some_and(|since| now - since >= Duration::from_millis(70))
                    || now - at >= Duration::from_millis(500)
            }
            Some((CollectionStatus::Failed(_) | CollectionStatus::RecoveryRequired(_), at)) => {
                now - at >= Duration::from_millis(300)
            }
            _ => false,
        }
    }
}

impl GripEvidence {
    fn record(&mut self, initial: BodyTruth, sample: &Sample, state: Option<GripState>) {
        if sample.cup_contact {
            self.first_contact.get_or_insert(sample.time);
        }
        match state {
            Some(GripState::Holding) => {
                self.first_hold.get_or_insert(sample.time);
            }
            Some(GripState::Released) if self.first_hold.is_some() => {
                self.released_over_tray
                    .get_or_insert(sample.puck_is_inside_tray());
            }
            Some(GripState::Engaging) if self.first_hold.is_none() && !sample.cup_contact => {
                self.engaged_in_air = true;
            }
            Some(GripState::Engaging | GripState::Failed) if self.released_over_tray.is_none() => {
                self.lost_grip |= self.first_hold.is_some();
            }
            _ => {}
        }
        if self.first_hold.is_some() && self.released_over_tray.is_none() {
            let [_, sideways, lift] = difference(sample.puck.position_m, initial.position_m);
            self.max_lift_m = self.max_lift_m.max(lift);
            self.sideways_m = self.sideways_m.max(sideways.abs());
            self.premature_tray_contact |= sample.tray_contact_before_release;
            if sideways.abs() >= 0.005 && !sample.puck_is_inside_tray() {
                let clearance = sample.rim_clearance();
                self.minimum_clearance_m = Some(
                    self.minimum_clearance_m
                        .map_or(clearance, |min| min.min(clearance)),
                );
            }
        }
    }
}

#[phoxal::scenario(ports = Ports)]
async fn pickup_and_transfer(ctx: ScenarioContext) -> Result<(), Error> {
    let rig = Rig::bind()?;
    ctx.wait(Duration::from_millis(150)).await?;
    let initial = ctx.wait_for(|boundary| rig.observe(boundary)).await?;
    let deadline = ctx.now()? + Duration::from_millis(13_500);
    ctx.at_boundary(|boundary| {
        world::ports(boundary)
            .collect
            .send_for(CollectionRequest::Start, Duration::from_millis(250))
    })?;

    let mut evidence = Evidence::default();
    let final_pose = ctx
        .wait_for(|boundary| {
            let Some(sample) = rig.observe(boundary)? else {
                return Ok(None);
            };
            evidence.record(&initial, &sample, boundary)?;
            Ok((evidence.finished(sample.time) || sample.time >= deadline).then_some(sample))
        })
        .await?;

    let terminal = evidence.terminal.map(|(status, _)| status);
    let delivered = terminal == Some(CollectionStatus::Delivered);
    ctx.check(
        "The robot confirms delivery from one request",
        delivered,
        &alloc::format!(
            "Collection status: {}.",
            status_detail(terminal.or(evidence.status))
        ),
    )?;
    if !delivered {
        return report_failure(&ctx, &rig, &final_pose, &evidence, terminal);
    }
    report_delivery(&ctx, &rig, &initial, &final_pose, &evidence)
}

fn report_delivery(
    ctx: &ScenarioContext,
    rig: &Rig,
    initial: &Sample,
    final_pose: &Sample,
    evidence: &Evidence,
) -> Result<(), Error> {
    ctx.check_with_bodies(
        "The arm stays raised while the rover drives",
        evidence
            .lowest_travel_lift_m
            .is_some_and(|lift| lift >= 0.029),
        &evidence.lowest_travel_lift_m.map_or_else(
            || "No drive telemetry was received.".into(),
            |lift| alloc::format!("Minimum carriage travel {:.1} mm.", mm(lift)),
        ),
        &[rig.carriage, rig.chassis],
    )?;
    let stop = evidence.nearest_stop.as_ref();
    ctx.check(
        "A fresh depth reading triggers the guard",
        stop.is_some(),
        &stop.map_or_else(
            || "No active approach and depth-confirmed stop were observed.".into(),
            |stop| alloc::format!("Guard stopped for a {:.0} mm reading.", mm(stop.depth_m)),
        ),
    )?;
    let settled = evidence.began_pickup.zip(stop).map(|((time, pose), stop)| {
        (
            pose.position_m[0] - initial.chassis.position_m[0],
            pose.position_m[0] - stop.forward_m,
            magnitude(pose.linear_velocity_m_s),
            time.saturating_sub(stop.at),
        )
    });
    ctx.check_with_bodies(
        "The rover settles before attempting pickup",
        settled.is_some_and(|(travel, overrun, speed, dwell)| {
            travel > 0.07
                && overrun.abs() < 0.05
                && speed <= 0.025
                && dwell >= Duration::from_millis(200)
                && !evidence.fixture_contact
        }),
        &settled.map_or_else(
            || "The guard stop or start of pickup was not observed.".into(),
            |(travel, overrun, speed, _)| {
                alloc::format!(
                    "Travel {:.0} mm. Overrun {:.0} mm. Pickup starts at {:.1} mm/s.",
                    mm(travel),
                    mm(overrun),
                    mm(speed)
                )
            },
        ),
        &[rig.chassis],
    )?;

    let grip = &evidence.grip;
    let contact_delay = grip
        .first_contact
        .zip(grip.first_hold)
        .and_then(|(contact, hold)| hold.checked_sub(contact));
    ctx.check_with_bodies(
        "The cup grips after physical contact with the puck",
        grip.engaged_in_air
            && contact_delay.is_some_and(|delay| (15..=150).contains(&delay.as_millis())),
        &contact_delay.map_or_else(
            || "No ordered contact and Holding measurements were observed.".into(),
            |delay| {
                alloc::format!(
                    "Engaged in free air: {}. Holding followed contact by {} ms.",
                    yes_no(grip.engaged_in_air),
                    delay.as_millis()
                )
            },
        ),
        &[rig.cup, rig.puck],
    )?;
    ctx.check_with_bodies(
        "The held puck clears the rim during transfer",
        grip.max_lift_m >= 0.025
            && grip.sideways_m >= 0.1
            && grip.minimum_clearance_m.is_some_and(|clearance| clearance >= 0.008)
            && !grip.lost_grip
            && !grip.premature_tray_contact,
        &grip.minimum_clearance_m.map_or_else(
            || "No suspended transfer path was observed.".into(),
            |clearance| alloc::format!(
                "Lift {:.1} mm. Sideways travel {:.0} mm. Minimum rim clearance {:.1} mm. Grip lost: {}.",
                mm(grip.max_lift_m), mm(grip.sideways_m), mm(clearance), yes_no(grip.lost_grip)
            ),
        ),
        &[rig.puck, rig.rim],
    )?;
    evidence.loaded_support.report(ctx, rig)?;
    ctx.check_with_bodies(
        "The cup releases above the tray interior",
        grip.released_over_tray == Some(true),
        if grip.released_over_tray == Some(true) {
            "The puck's full footprint was inside the tray when Released was observed."
        } else {
            "Release above the interior of the tray was not observed."
        },
        &[rig.cup, rig.puck, rig.floor],
    )?;
    let [x, y] = final_pose.tray_offset().map(mm);
    ctx.check_with_bodies(
        "The released puck settles on the tray floor",
        evidence
            .floor_settled_since
            .is_some_and(|since| final_pose.time - since >= Duration::from_millis(70)),
        &alloc::format!(
            "Tray centre offset ({x:.1}, {y:.1}) mm. Floor contact: {}. Puck speed {:.1} mm/s.",
            yes_no(final_pose.floor_contact),
            mm(magnitude(final_pose.puck.linear_velocity_m_s))
        ),
        &[rig.puck, rig.floor],
    )?;
    evidence
        .base
        .report(ctx, rig.chassis, evidence.fixture_contact)
}

fn report_failure(
    ctx: &ScenarioContext,
    rig: &Rig,
    final_pose: &Sample,
    evidence: &Evidence,
    terminal: Option<CollectionStatus>,
) -> Result<(), Error> {
    if evidence.began_pickup.is_some() {
        evidence
            .base
            .report(ctx, rig.chassis, evidence.fixture_contact)?;
    }
    if evidence.grip.first_hold.is_some() {
        evidence.loaded_support.report(ctx, rig)?;
    }
    match terminal {
        Some(CollectionStatus::Failed(CollectionFailure::RouteBlocked)) => ctx.check(
            "A blocked route keeps drive and pickup disabled",
            !evidence.drove && evidence.max_travel_m <= 0.02 && evidence.began_pickup.is_none(),
            &alloc::format!(
                "Drive admitted: {}. Maximum rover travel {:.1} mm. Pickup attempted: {}.",
                yes_no(evidence.drove),
                mm(evidence.max_travel_m),
                yes_no(evidence.began_pickup.is_some())
            ),
        ),
        Some(CollectionStatus::Failed(CollectionFailure::StopNotObserved)) => ctx.check(
            "A missed depth stop withholds pickup",
            evidence.drove && evidence.began_pickup.is_none() && !evidence.grip.engaged_in_air,
            &alloc::format!(
                "Drive admitted: {}. Pickup attempted: {}.",
                yes_no(evidence.drove),
                yes_no(evidence.began_pickup.is_some())
            ),
        ),
        Some(CollectionStatus::Failed(CollectionFailure::StationNotReached)) => ctx.check(
            "A stop away from the station withholds pickup",
            evidence.drove
                && evidence.nearest_stop.is_some()
                && evidence.began_pickup.is_none()
                && !evidence.grip.engaged_in_air,
            &alloc::format!(
                "Guard stop observed: {}. Rover travelled {:.0} mm. Pickup attempted: {}.",
                yes_no(evidence.nearest_stop.is_some()),
                mm(evidence.max_travel_m),
                yes_no(evidence.began_pickup.is_some()),
            ),
        ),
        Some(CollectionStatus::Failed(CollectionFailure::FeedbackUnavailable))
            if !evidence.drove =>
        {
            ctx.check(
                "Unavailable feedback keeps drive and pickup disabled",
                evidence.max_travel_m <= 0.02
                    && evidence.began_pickup.is_none()
                    && !evidence.grip.engaged_in_air,
                &alloc::format!(
                    "Maximum rover travel {:.1} mm. Pickup attempted: {}.",
                    mm(evidence.max_travel_m),
                    yes_no(evidence.began_pickup.is_some()),
                ),
            )
        }
        Some(CollectionStatus::Failed(CollectionFailure::GripNotAcquired)) => ctx.check(
            "A missed grip withholds transfer and release",
            evidence.began_pickup.is_some()
                && evidence.grip.first_hold.is_none()
                && !evidence.reached_transfer
                && !evidence.reached_release,
            &alloc::format!(
                "Cup contacted puck: {}. Transfer attempted: {}. Release attempted: {}.",
                yes_no(evidence.grip.first_contact.is_some()),
                yes_no(evidence.reached_transfer),
                yes_no(evidence.reached_release)
            ),
        ),
        Some(CollectionStatus::Failed(CollectionFailure::TrayOccupied)) => ctx.check(
            "An occupied tray keeps the rover from collecting again",
            final_pose.puck_has_settled()
                && !evidence.drove
                && evidence.max_travel_m <= 0.02
                && evidence.began_pickup.is_none(),
            &alloc::format!(
                "Existing puck on the floor: {}. Drive admitted: {}. Pickup attempted: {}.",
                yes_no(final_pose.puck_has_settled()),
                yes_no(evidence.drove),
                yes_no(evidence.began_pickup.is_some()),
            ),
        ),
        _ => Ok(()),
    }
}

fn status_detail(status: Option<CollectionStatus>) -> alloc::string::String {
    let detail = match status {
        None => "No current collection status was received",
        Some(CollectionStatus::Idle) => "Idle",
        Some(CollectionStatus::Preparing) => "Preparing",
        Some(CollectionStatus::Driving) => "Driving",
        Some(CollectionStatus::Settling) => "Settling",
        Some(CollectionStatus::Picking) => "Picking",
        Some(CollectionStatus::Transferring) => "Transferring",
        Some(CollectionStatus::Releasing) => "Releasing",
        Some(CollectionStatus::Delivered) => "Delivered",
        Some(CollectionStatus::Failed(reason)) => failure_detail(reason),
        Some(CollectionStatus::RecoveryRequired(reason)) => {
            return alloc::format!("Recovery required. {}", failure_detail(reason));
        }
    };
    detail.into()
}

fn failure_detail(reason: CollectionFailure) -> &'static str {
    match reason {
        CollectionFailure::RouteBlocked => "Route blocked before drive was admitted",
        CollectionFailure::StopNotObserved => "No depth stop before the drive request expired",
        CollectionFailure::StationNotReached => {
            "The rover stopped outside the pickup station window"
        }
        CollectionFailure::DriveFault => "Drive feedback indicated a fault",
        CollectionFailure::BaseUnstable => "Rover motion exceeded the stop requirement",
        CollectionFailure::FeedbackUnavailable => "Required feedback was unavailable",
        CollectionFailure::PositionNotReached => "An actuator did not reach its target position",
        CollectionFailure::GripNotAcquired => "No grip at the pickup station",
        CollectionFailure::GripLost => "Grip was lost during transfer",
        CollectionFailure::TrayOccupied => "The receiving tray was already occupied",
        CollectionFailure::TrayUnconfirmed => "Tray occupancy was not confirmed after release",
        CollectionFailure::Aborted => "Collection aborted",
        CollectionFailure::DeadlineElapsed => "Collection deadline elapsed",
    }
}

fn fresh<V: Copy>(sample: Option<Stamped<V>>, now: Duration) -> Option<V> {
    sample
        .filter(|sample| sample.remaining_validity(now).is_some())
        .map(|sample| sample.value)
}

fn mm(metres: f64) -> f64 {
    metres * 1000.
}

fn yes_no(value: bool) -> &'static str {
    if value { "yes" } else { "no" }
}

fn magnitude(vector: [f64; 3]) -> f64 {
    libm::sqrt(dot(vector, vector))
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a.into_iter().zip(b).map(|(x, y)| x * y).sum()
}

fn difference(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    core::array::from_fn(|i| a[i] - b[i])
}

fn cross([ax, ay, az]: [f64; 3], [bx, by, bz]: [f64; 3]) -> [f64; 3] {
    [ay * bz - az * by, az * bx - ax * bz, ax * by - ay * bx]
}

fn rotate([x, y, z, w]: [f64; 4], vector: [f64; 3]) -> [f64; 3] {
    let rotation_axis = [x, y, z];
    let tangent = cross(rotation_axis, vector);
    let normal = cross(rotation_axis, tangent);
    core::array::from_fn(|i| vector[i] + 2. * (w * tangent[i] + normal[i]))
}
