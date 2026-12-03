#![no_std]

extern crate alloc;

use core::time::Duration;
use phoxal::{
    api::Error,
    capabilities::vacuum::GripState,
    port::{CommandOut, Stamped, StateIn},
    scenario::{Context, ScenarioContext},
};
use phoxal_collector_collection::{CollectionFailure, CollectionRequest, CollectionStatus};

const RECOVERY: CollectionStatus = CollectionStatus::RecoveryRequired(CollectionFailure::Aborted);

#[phoxal::ports]
pub struct Ports {
    pub collect: CommandOut<CollectionRequest>,
    pub status: StateIn<CollectionStatus>,
    pub grip: StateIn<GripState>,
}

#[phoxal::scenario(ports = Ports)]
async fn abort_loaded_pickup(ctx: ScenarioContext) -> Result<(), Error> {
    let chassis = world::body(&["robot", "frame"], "chassis")?;
    let puck = world::body(&["payload"], "puck")?;
    let cup = world::body(&["robot", "arm", "tool"], "tool")?;
    ctx.wait(Duration::from_millis(150)).await?;
    let initial_height = ctx.body(puck).await?.position_m[2];
    send(&ctx, CollectionRequest::Start)?;
    let pickup_deadline = ctx.now()? + Duration::from_secs(8);
    let lifted = ctx
        .wait_for(|boundary| {
            let now = Duration::from_nanos(boundary.now_ns());
            let ports = world::ports(boundary);
            if fresh(ports.status.latest()?, now) == Some(CollectionStatus::Transferring)
                && fresh(ports.grip.latest()?, now) == Some(GripState::Holding)
                && boundary.touching(puck, cup)? == Some(true)
                && let Some(pose) = boundary.body(puck)?
            {
                let rise = pose.position_m[2] - initial_height;
                if rise >= 0.008 {
                    return Ok(Some(Some(rise)));
                }
            }
            Ok((now >= pickup_deadline).then_some(None))
        })
        .await?;
    ctx.check_with_bodies(
        "The cup lifts the puck before Abort",
        lifted.is_some(),
        &alloc::format!(
            "Lift above the pickup surface: {:.1} mm.",
            lifted.unwrap_or(0.) * 1000.
        ),
        &[cup, puck],
    )?;
    if lifted.is_none() {
        return Ok(());
    }

    let at_abort = ctx.body(chassis).await?;
    send(&ctx, CollectionRequest::Abort)?;
    ctx.check(
        "A loaded Abort requires recovery",
        wait_for_status(&ctx, RECOVERY).await?,
        "Expected Recovery required with the reason Aborted after lifting the puck.",
    )?;

    send(&ctx, CollectionRequest::Reset)?;
    let (still_in_recovery, released) = observe_recovery(&ctx).await?;
    ctx.check(
        "An early Reset leaves recovery active",
        still_in_recovery && released,
        match (still_in_recovery, released) {
            (true, true) => "Recovery required stayed active after the simulated vacuum released.",
            (true, false) => "The simulated vacuum did not report Released before the deadline.",
            (false, _) => "Collection did not stay in Recovery required after the early Reset.",
        },
    )?;

    send(&ctx, CollectionRequest::Start)?;
    let (still_in_recovery, _) = observe_recovery(&ctx).await?;
    let after_abort = ctx.body(chassis).await?;
    let [x, y, _] =
        core::array::from_fn(|axis| after_abort.position_m[axis] - at_abort.position_m[axis]);
    let drift = libm::hypot(x, y);
    ctx.check_with_bodies(
        "Start cannot restart a collection in recovery",
        still_in_recovery && drift <= 0.012,
        &alloc::format!(
            "Rover drift from Abort through the refused Start: {:.1} mm.",
            drift * 1000.
        ),
        &[chassis],
    )?;

    send(&ctx, CollectionRequest::Reset)?;
    ctx.check(
        "A separate Reset returns the collector to Idle",
        wait_for_status(&ctx, CollectionStatus::Idle).await?,
        "Expected Idle after the grip cleared, the tray was empty, and the base was stationary.",
    )
}

fn send(ctx: &ScenarioContext, request: CollectionRequest) -> Result<(), Error> {
    ctx.at_boundary(|boundary| {
        world::ports(boundary)
            .collect
            .send_for(request, Duration::from_millis(250))
    })
}

async fn wait_for_status(ctx: &ScenarioContext, expect: CollectionStatus) -> Result<bool, Error> {
    let deadline = ctx.now()? + Duration::from_millis(100);
    ctx.wait_for(|boundary| {
        let now = Duration::from_nanos(boundary.now_ns());
        if status(boundary, now)? == Some(expect) {
            return Ok(Some(true));
        }
        Ok((now >= deadline).then_some(false))
    })
    .await
}

async fn observe_recovery(ctx: &ScenarioContext) -> Result<(bool, bool), Error> {
    let deadline = ctx.now()? + Duration::from_millis(300);
    let mut observed = false;
    let mut released = false;
    ctx.wait_for(|boundary| {
        let now = Duration::from_nanos(boundary.now_ns());
        released |= fresh(world::ports(boundary).grip.latest()?, now) == Some(GripState::Released);
        if let Some(state) = status(boundary, now)? {
            if state != RECOVERY {
                return Ok(Some((false, released)));
            }
            observed = true;
        }
        Ok((now >= deadline).then_some((observed, released)))
    })
    .await
}

fn status(boundary: &mut Context, now: Duration) -> Result<Option<CollectionStatus>, Error> {
    Ok(fresh(world::ports(boundary).status.latest()?, now))
}

fn fresh<T>(sample: Option<Stamped<T>>, now: Duration) -> Option<T> {
    sample
        .filter(|sample| sample.remaining_validity(now).is_some())
        .map(|sample| sample.value)
}
