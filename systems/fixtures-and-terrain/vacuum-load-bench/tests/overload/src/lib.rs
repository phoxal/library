#![no_std]

extern crate alloc;

use core::time::Duration;
use phoxal::{
    api::Error,
    capabilities::vacuum::{GripState, SetVacuum, VacuumClient},
    scenario::{Frame, ScenarioContext, SpawnTemplate},
};

#[derive(phoxal::Resources)]
struct Resources {
    support_plate: SpawnTemplate,
    support_position: Frame,
}

#[phoxal::ports]
pub struct Ports {
    pub vacuum: VacuumClient,
}

#[phoxal::scenario(ports = Ports)]
async fn vacuum_overload(ctx: ScenarioContext, resources: Resources) -> Result<(), Error> {
    let payload = world::body(&["payload"], "load")?;
    let cup = world::body(&["rig", "cup"], "tool")?;
    let worktop = world::body(&["table"], "top")?;
    let support = ctx
        .spawn(&resources.support_plate, resources.support_position.pose())
        .await?;
    ctx.wait_until(Duration::from_millis(200)).await?;

    let lifetime = Duration::from_millis(950);
    engage(&ctx, lifetime)?;
    let expiry = ctx.now()? + lifetime;
    let seal_limit = Duration::from_millis(500);
    let sealed = ctx
        .wait_for(|boundary| {
            let contact = boundary.touching(payload, cup)?;
            let grip = world::ports(boundary).vacuum.grip.latest()?;
            if contact == Some(true)
                && grip.is_some_and(|sample| sample.value == GripState::Holding)
            {
                return Ok(Some(true));
            }
            Ok((Duration::from_nanos(boundary.now_ns()) >= seal_limit).then_some(false))
        })
        .await?;
    ctx.check(
        "The cup grips the supported test load",
        sealed,
        "The load rests on a removable plate during engagement.",
    )?;
    ctx.wait_until(Duration::from_millis(550)).await?;
    let start_height = ctx.body(payload).await?.position_m[2];
    let start_cup = ctx.body(cup).await?.position_m;
    let withdrawal_requested = ctx.now()?;
    ctx.remove(&support).await?;

    let settling_time = Duration::from_millis(950);
    let mut grip_failed = None;
    let mut cleared_before_expiry = false;
    let (drop_m, cup_motion_m, rested) = ctx
        .wait_for(|boundary| {
            let now = Duration::from_nanos(boundary.now_ns());
            let grip = world::ports(boundary).vacuum.grip.latest()?;
            if let Some(sample) = grip {
                if sample.value == GripState::Failed {
                    grip_failed.get_or_insert(now);
                }
                cleared_before_expiry |= grip_failed.is_some() && sample.value != GripState::Failed;
            }
            let support_contact = boundary.touching(payload, worktop)?;
            let poses = boundary.body(payload)?.zip(boundary.body(cup)?);
            if now >= settling_time
                && let Some(((payload, cup), support_contact)) = poses.zip(support_contact)
            {
                let cup_motion = cup
                    .position_m
                    .into_iter()
                    .zip(start_cup)
                    .map(|(after, before)| (after - before).abs())
                    .fold(0., f64::max);
                return Ok(Some((
                    start_height - payload.position_m[2],
                    cup_motion,
                    support_contact,
                )));
            }
            Ok(None)
        })
        .await?;
    ctx.check(
        "The steel load exceeds the cup’s holding limit",
        grip_failed.is_some()
            && rested
            && (0.036..0.048).contains(&drop_m)
            && cup_motion_m < 0.0001,
        &alloc::format!(
            "{} Load dropped {:.0} mm. The fixed cup moved {:.2} mm.",
            grip_failed.map_or_else(
                || "No Failed grip was observed before command expiry.".into(),
                |time| alloc::format!(
                    "Grip reported Failed {} ms after support withdrawal.",
                    (time - withdrawal_requested).as_millis(),
                ),
            ),
            drop_m * 1000.,
            cup_motion_m * 1000.,
        ),
    )?;

    let expiry_observed = ctx
        .wait_for(|boundary| {
            let now = Duration::from_nanos(boundary.now_ns());
            let grip = world::ports(boundary).vacuum.grip.latest()?;
            if let Some(sample) = grip {
                if sample.published_at < expiry {
                    cleared_before_expiry |= sample.value != GripState::Failed;
                } else if sample.value == GripState::Released {
                    return Ok(Some(Some(now - expiry)));
                }
            }
            Ok((now >= expiry + Duration::from_millis(100)).then_some(None))
        })
        .await?;
    ctx.check(
        "Command expiry clears the failed grip",
        !cleared_before_expiry
            && expiry_observed.is_some_and(|elapsed| elapsed <= Duration::from_millis(50)),
        &match (cleared_before_expiry, expiry_observed) {
            (true, _) => "The failed grip cleared before the command expired.".into(),
            (false, None) => "No Released state was observed after expiry.".into(),
            (false, Some(elapsed)) => alloc::format!(
                "Released was observed {} ms after expiry.",
                elapsed.as_millis()
            ),
        },
    )?;

    engage(&ctx, Duration::from_millis(300))?;
    let retry_limit = ctx.now()? + Duration::from_millis(220);
    let retried = ctx
        .wait_for(|boundary| {
            let contact = boundary.touching(payload, cup)?;
            let grip = world::ports(boundary).vacuum.grip.latest()?;
            if let Some(sample) = grip {
                if sample.value == GripState::Holding {
                    return Ok(Some(false));
                }
                if contact == Some(false) && sample.value == GripState::Engaging {
                    return Ok(Some(true));
                }
            }
            Ok((Duration::from_nanos(boundary.now_ns()) >= retry_limit).then_some(false))
        })
        .await?;
    ctx.check(
        "A fresh request can engage again",
        retried,
        "The cup reports Engaging in free air with the load still out of reach.",
    )
}

fn engage(ctx: &ScenarioContext, lifetime: Duration) -> Result<(), Error> {
    ctx.at_boundary(|boundary| {
        world::ports(boundary)
            .vacuum
            .set
            .set_for(SetVacuum { engaged: true }, lifetime)
    })
}
