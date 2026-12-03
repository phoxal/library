#![no_std]

extern crate alloc;

use core::time::Duration;
use phoxal::{
    api::Error,
    capabilities::vacuum::GripState,
    port::{CommandOut, Stamped, StateIn},
    scenario::ScenarioContext,
};
use phoxal_collector_collection::{CollectionFailure, CollectionRequest, CollectionStatus};

const RECOVERY: CollectionStatus = CollectionStatus::RecoveryRequired(CollectionFailure::GripLost);
const LOAD_N: f64 = 40.;
const LOAD_DURATION: Duration = Duration::from_millis(25);

#[phoxal::ports]
pub struct Ports {
    pub collect: CommandOut<CollectionRequest>,
    pub status: StateIn<CollectionStatus>,
    pub grip: StateIn<GripState>,
}

#[phoxal::scenario(ports = Ports)]
async fn grip_loss_during_pickup(ctx: ScenarioContext) -> Result<(), Error> {
    let chassis = world::body(&["robot", "frame"], "chassis")?;
    let puck = world::body(&["payload"], "puck")?;
    let cup = world::body(&["robot", "arm", "tool"], "tool")?;
    let floor = world::body(&["robot", "tray"], "floor")?;
    ctx.wait(Duration::from_millis(150)).await?;
    let station_height = ctx.body(puck).await?.position_m[2];
    ctx.at_boundary(|boundary| {
        world::ports(boundary)
            .collect
            .send_for(CollectionRequest::Start, Duration::from_millis(250))
    })?;

    let pickup_deadline = ctx.now()? + Duration::from_secs(8);
    let lifted = ctx
        .wait_for(|boundary| {
            let now = Duration::from_nanos(boundary.now_ns());
            let ports = world::ports(boundary);
            let pose = boundary.body(puck)?;
            let contact = boundary.touching(puck, cup)?;
            if fresh(ports.status.latest()?, now) == Some(CollectionStatus::Transferring)
                && fresh(ports.grip.latest()?, now) == Some(GripState::Holding)
                && contact == Some(true)
                && let Some(pose) = pose
                && pose.position_m[2] - station_height >= 0.008
            {
                return Ok(Some(Some(pose.position_m[2])));
            }
            Ok((now >= pickup_deadline).then_some(None))
        })
        .await?;
    ctx.check_with_bodies(
        "The cup lifts the puck before the load is applied",
        lifted.is_some(),
        &lifted.map_or_else(
            || "The puck did not rise 8 mm while touching the cup with a Holding grip.".into(),
            |height| {
                alloc::format!(
                    "The cup held the puck {:.1} mm above the pickup position.",
                    (height - station_height) * 1000.
                )
            },
        ),
        &[cup, puck],
    )?;
    let Some(lifted_height) = lifted else {
        return Ok(());
    };

    let before = ctx.body(chassis).await?;
    ctx.at_boundary(|boundary| {
        boundary.apply_force(
            puck,
            [0.; 3],
            [0., 0., -LOAD_N],
            LOAD_DURATION.as_nanos() as u64,
        )
    })?;
    let deadline = ctx.now()? + Duration::from_millis(300);
    let mut grip_failed = false;
    let mut drop_m: f64 = 0.;
    let mut began_delivery = false;
    let mut reached_floor = false;
    let mut last_status = None;
    let mut left_recovery = false;
    let mut peak_drift: f64 = 0.;
    ctx.wait_for(|boundary| {
        let now = Duration::from_nanos(boundary.now_ns());
        let ports = world::ports(boundary);
        grip_failed |= fresh(ports.grip.latest()?, now) == Some(GripState::Failed);
        if let Some(status) = fresh(ports.status.latest()?, now) {
            began_delivery |= matches!(
                status,
                CollectionStatus::Releasing | CollectionStatus::Delivered
            );
            left_recovery |= last_status == Some(RECOVERY) && status != RECOVERY;
            last_status = Some(status);
        }
        reached_floor |= boundary.touching(puck, floor)? == Some(true);
        let contact = boundary.touching(puck, cup)?;
        if contact == Some(false)
            && let Some(pose) = boundary.body(puck)?
        {
            drop_m = drop_m.max(lifted_height - pose.position_m[2]);
        }
        if let Some(pose) = boundary.body(chassis)? {
            let [x, y, _] = pose.position_m;
            peak_drift = peak_drift.max(libm::hypot(
                x - before.position_m[0],
                y - before.position_m[1],
            ));
        }
        Ok((now >= deadline).then_some(()))
    })
    .await?;

    ctx.check_with_bodies(
        "The applied load breaks the vacuum grip",
        grip_failed && drop_m >= 0.005,
        &alloc::format!(
            "{LOAD_N:.0} N for {} ms. The puck fell {:.1} mm after separating. {}",
            LOAD_DURATION.as_millis(),
            drop_m * 1000.,
            if grip_failed {
                "The grip reported Failed."
            } else {
                "The grip never reported Failed."
            },
        ),
        &[puck, cup],
    )?;
    ctx.check(
        "Collection reports Grip lost and requires recovery",
        last_status == Some(RECOVERY) && !began_delivery && !left_recovery,
        match (last_status, began_delivery, left_recovery) {
            (_, true, _) => "Collection entered release or delivery after the load was applied.",
            (_, false, true) => "Collection left Recovery required during the observation window.",
            (Some(RECOVERY), false, false) => {
                "Recovery required stayed active through the observation window."
            }
            (None, false, false) => {
                "Collection stopped publishing current status after the load was applied."
            }
            _ => "Collection never settled in Recovery required with reason Grip lost.",
        },
    )?;
    ctx.check_with_bodies(
        "The rover stays at the station and the tray stays clear",
        !reached_floor && peak_drift <= 0.012,
        &alloc::format!(
            "Peak planar rover drift was {:.1} mm. Puck contact with the tray floor: {}.",
            peak_drift * 1000.,
            if reached_floor {
                "observed"
            } else {
                "none observed"
            },
        ),
        &[chassis, floor, puck],
    )
}

fn fresh<T>(sample: Option<Stamped<T>>, now: Duration) -> Option<T> {
    sample
        .filter(|sample| sample.remaining_validity(now).is_some())
        .map(|sample| sample.value)
}
