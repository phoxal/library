#![no_std]

extern crate alloc;

use core::time::Duration;
use phoxal::{
    api::{AngularVelocity, Error, Velocity},
    port::{CommandOut, Stamped, StateIn},
    scenario::ScenarioContext,
};
use phoxal_depth_guided_drive::DriveStatus;
use phoxal_depth_obstacle::ObstacleState;
use phoxal_differential_api::Drive;

#[phoxal::ports]
pub struct Ports {
    pub request: CommandOut<Drive>,
    pub obstacle: StateIn<ObstacleState>,
    pub status: StateIn<DriveStatus>,
}

#[phoxal::scenario(ports = Ports)]
async fn visible_post_holds_forward_motion(ctx: ScenarioContext) -> Result<(), Error> {
    let post = world::body(&["post"], "post")?;
    let chassis = world::body(&["robot", "frame"], "chassis")?;
    ctx.wait_until(Duration::from_millis(220)).await?;
    let depth = ctx
        .wait_for(|boundary| {
            let depth = fresh(world::ports(boundary).obstacle.latest()?, boundary.now_ns());
            Ok((depth.is_some() || boundary.now_ns() >= 400_000_000).then_some(depth))
        })
        .await?;
    let obstacle = match depth {
        Some(ObstacleState::Near { nearest }) => alloc::format!(
            "Nearest depth {:.0} mm. The forward stop threshold is 480 mm.",
            nearest.0 * 1000.
        ),
        Some(ObstacleState::Clear { nearest }) => alloc::format!(
            "Depth reported clear at {:.0} mm even though the post is within 480 mm of the camera.",
            nearest.0 * 1000.
        ),
        _ => "No fresh, usable depth sample arrived.".into(),
    };
    ctx.check_with_bodies(
        "Depth detects the visible part of the post",
        matches!(depth, Some(ObstacleState::Near { nearest }) if (0.40..=0.48).contains(&nearest.0)),
        &obstacle,
        &[post],
    )?;

    let before = ctx.body(chassis).await?;
    let requested = ctx.now()?;
    ctx.at_boundary(|boundary| {
        world::ports(boundary).request.set_for(
            Drive {
                forward: Velocity(0.20),
                yaw: AngularVelocity(0.0),
            },
            Duration::from_millis(460),
        )
    })?;
    ctx.wait(Duration::from_millis(230)).await?;
    let max_wait = requested + Duration::from_millis(320);
    let status = ctx
        .wait_for(|boundary| {
            let status = fresh(world::ports(boundary).status.latest()?, boundary.now_ns());
            Ok(
                (status.is_some() || Duration::from_nanos(boundary.now_ns()) >= max_wait)
                    .then_some(status),
            )
        })
        .await?;
    let after = ctx.body(chassis).await?;
    let travel = libm::hypot(
        after.position_m[0] - before.position_m[0],
        after.position_m[1] - before.position_m[1],
    );
    ctx.check_with_bodies(
        "The rover holds while the drive request is still valid",
        status == Some(DriveStatus::BlockedByObstacle)
            && travel < 0.008
            && ctx.now()? < requested + Duration::from_millis(460),
        &alloc::format!(
            "{} The chassis moved {:.1} mm while the forward request was active.",
            status.map_or("No current drive status.", DriveStatus::description),
            travel * 1000.
        ),
        &[chassis, post],
    )
}

fn fresh<T>(sample: Option<Stamped<T>>, now_ns: u64) -> Option<T> {
    sample
        .filter(|sample| {
            sample
                .remaining_validity(Duration::from_nanos(now_ns))
                .is_some()
        })
        .map(|sample| sample.value)
}
