#![no_std]

extern crate alloc;

use core::time::Duration;
use phoxal::{
    api::{AngularVelocity, Error, Velocity},
    port::{CommandOut, StateIn},
    scenario::ScenarioContext,
};
use phoxal_depth_guided_drive::DriveStatus;
use phoxal_depth_obstacle::ObstacleState;
use phoxal_differential_api::{Drive, Odometry};

#[phoxal::ports]
pub struct Ports {
    pub request: CommandOut<Drive>,
    pub obstacle: StateIn<ObstacleState>,
    pub status: StateIn<DriveStatus>,
    pub odometry: StateIn<Odometry>,
}

#[phoxal::scenario(ports = Ports)]
async fn mission_stops_on_depth(ctx: ScenarioContext) -> Result<(), Error> {
    let chassis = world::body(&["robot", "frame"], "chassis")?;
    let barrier = world::body(&["barrier"], "panel")?;
    ctx.wait_until(Duration::from_millis(200)).await?;
    let initial = ctx.body(chassis).await?;
    let initial_depth = ctx
        .wait_for(|boundary| {
            let time = Duration::from_nanos(boundary.now_ns());
            if let Some(sample) = world::ports(boundary).obstacle.latest()?
                && sample.remaining_validity(time).is_some()
                && let ObstacleState::Clear { nearest } = sample.value
            {
                return Ok(Some(Some(nearest.0)));
            }
            Ok((time >= Duration::from_millis(450)).then_some(None))
        })
        .await?;
    ctx.check(
        "The camera reports a clear route before the drive request",
        initial_depth.is_some(),
        &initial_depth.map_or_else(
            || "No fresh clear reading arrived.".into(),
            |metres| alloc::format!("Nearest sampled surface is {:.0} mm away.", metres * 1000.),
        ),
    )?;

    let duration = Duration::from_millis(1250);
    ctx.at_boundary(|boundary| {
        world::ports(boundary).request.set_for(
            Drive {
                forward: Velocity(0.25),
                yaw: AngularVelocity(0.0),
            },
            duration,
        )
    })?;
    let limit = ctx.now()? + duration;

    let moving = ctx
        .wait_for(|boundary| {
            let time = Duration::from_nanos(boundary.now_ns());
            let status = world::ports(boundary).status.latest()?;
            if status.is_some_and(|sample| sample.value == DriveStatus::Driving) {
                return Ok(Some(true));
            }
            Ok((time >= limit).then_some(false))
        })
        .await?;
    ctx.check(
        "The drive Behavior admits the request",
        moving,
        "The Scenario sends one continuous drive request.",
    )?;
    let stop = ctx
        .wait_for(|boundary| {
            let time = Duration::from_nanos(boundary.now_ns());
            let ports = world::ports(boundary);
            if let (Some(status), Some(depth)) = (ports.status.latest()?, ports.obstacle.latest()?)
                && status.value == DriveStatus::BlockedByObstacle
                && depth.remaining_validity(time).is_some()
                && let ObstacleState::Near { nearest } = depth.value
            {
                return Ok(Some(Some((time, depth.published_at, nearest.0))));
            }
            Ok((time >= limit).then_some(None))
        })
        .await?;
    let triggered = ctx.body(chassis).await?;
    ctx.check(
        "The drive Behavior stops for a fresh depth reading",
        stop.is_some(),
        &stop.map_or_else(
            || "The Behavior reported no obstacle stop before the request expired.".into(),
            |(time, captured, metres)| {
                alloc::format!(
                    "Depth {:.0} mm. Captured at {} ms. Stop observed at {} ms.",
                    metres * 1000.,
                    captured.as_millis(),
                    time.as_millis(),
                )
            },
        ),
    )?;

    ctx.wait(Duration::from_millis(300)).await?;
    let odometry_limit = ctx.now()? + Duration::from_millis(60);
    let wheel_speed = ctx
        .wait_for(|boundary| {
            let now = Duration::from_nanos(boundary.now_ns());
            if let Some(sample) = world::ports(boundary).odometry.latest()?
                && sample.remaining_validity(now).is_some()
            {
                return Ok(Some(Some(sample.value.forward.0)));
            }
            Ok((now >= odometry_limit).then_some(None))
        })
        .await?;
    let end = ctx.body(chassis).await?;
    let panel = ctx.body(barrier).await?;
    let travel = end.position_m[0] - initial.position_m[0];
    let overrun = end.position_m[0] - triggered.position_m[0];
    let distance = panel.position_m[0] - end.position_m[0];
    let speed = end.linear_velocity_m_s[0];
    let request_current = ctx.now()? < limit;
    ctx.check(
        "The robot settles while the original drive request is still valid",
        request_current && travel > 0.07 && overrun.abs() < 0.05 && distance > 0.55
            && speed.abs() < 0.045 && wheel_speed.is_some_and(|estimate| estimate.abs() < 0.045),
        &alloc::format!(
            "Travel {:.0} mm. Overrun {:.0} mm. Barrier centre {:.0} mm ahead. Chassis speed {:.1} mm/s.",
            travel * 1000., overrun * 1000., distance * 1000., speed * 1000.,
        ),
    )
}
