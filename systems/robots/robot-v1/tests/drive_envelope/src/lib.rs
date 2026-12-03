#![no_std]

extern crate alloc;

use core::time::Duration;
use phoxal::{
    api::{AngularVelocity, Error, Velocity},
    port::{CommandOut, StateIn},
    scenario::{BodyTruth, ScenarioContext},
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
async fn forward_camera_guards_straight_drive(ctx: ScenarioContext) -> Result<(), Error> {
    let chassis = world::body(&["robot", "frame"], "chassis")?;
    ctx.wait_until(Duration::from_millis(220)).await?;

    let mut before = ctx.body(chassis).await?;
    for (forward, yaw, expected, name) in [
        (
            -0.18,
            0.0,
            DriveStatus::ReverseOutsideCoverage,
            "A reverse request keeps the rover stopped",
        ),
        (
            0.0,
            0.40,
            DriveStatus::TurnOutsideCoverage,
            "An in-place turn request keeps the rover stopped",
        ),
    ] {
        send(&ctx, forward, yaw, Duration::from_millis(300))?;
        ctx.wait(Duration::from_millis(180)).await?;
        let after = ctx.body(chassis).await?;
        let (status, front_depth) = observations(&ctx).await?;
        let travel = travel(before, after);
        let yaw = yaw_change(before, after);
        ctx.check_with_bodies(
            name,
            front_depth.is_some()
                && status == Some(expected)
                && travel < 0.018
                && yaw.abs() < 0.025,
            &alloc::format!(
                "{} {} The chassis moved {:.1} mm and turned {:.2}°.",
                status_description(status),
                front_depth.map_or_else(
                    || "No fresh, clear front reading.".into(),
                    |distance| alloc::format!("Clear front depth {:.0} mm.", distance * 1000.)
                ),
                travel * 1000.,
                display_degrees(yaw),
            ),
            &[chassis],
        )?;
        before = after;
    }

    send(&ctx, 0.15, 0.0, Duration::from_millis(750))?;
    ctx.wait(Duration::from_millis(420)).await?;
    let moving = ctx.body(chassis).await?;
    let (status, front_depth) = observations(&ctx).await?;
    let advance = moving.position_m[0] - before.position_m[0];
    ctx.check_with_bodies(
        "A new straight-forward request moves the chassis",
        front_depth.is_some() && status == Some(DriveStatus::Driving) && advance > 0.033,
        &alloc::format!(
            "{} The chassis advanced {:.1} mm.",
            status_description(status),
            advance * 1000.
        ),
        &[chassis],
    )?;

    send(&ctx, 0.15, 0.4, Duration::from_millis(500))?;
    ctx.wait(Duration::from_millis(320)).await?;
    let stopped = ctx.body(chassis).await?;
    let (status, front_depth) = observations(&ctx).await?;
    let overrun = travel(moving, stopped);
    let yaw = yaw_change(moving, stopped);
    let speed = libm::hypot(
        stopped.linear_velocity_m_s[0],
        stopped.linear_velocity_m_s[1],
    );
    ctx.check_with_bodies(
        "A turn request stops the active straight drive",
        front_depth.is_some() && status == Some(DriveStatus::TurnOutsideCoverage) && overrun < 0.055
            && yaw.abs() < 0.035 && speed < 0.04,
        &alloc::format!("{} The chassis traveled {:.1} mm after the request, turned {:.2}°, and settled at {:.1} mm/s.", status_description(status), overrun * 1000., display_degrees(yaw), speed * 1000.),
        &[chassis],
    )
}

fn send(ctx: &ScenarioContext, forward: f64, yaw: f64, validity: Duration) -> Result<(), Error> {
    ctx.at_boundary(|boundary| {
        world::ports(boundary).request.set_for(
            Drive {
                forward: Velocity(forward),
                yaw: AngularVelocity(yaw),
            },
            validity,
        )
    })
}

async fn observations(ctx: &ScenarioContext) -> Result<(Option<DriveStatus>, Option<f64>), Error> {
    let deadline = ctx.now()? + Duration::from_millis(60);
    ctx.wait_for(|boundary| {
        let now = Duration::from_nanos(boundary.now_ns());
        let ports = world::ports(boundary);
        let status = ports
            .status
            .latest()?
            .filter(|sample| sample.remaining_validity(now).is_some());
        let depth = ports
            .obstacle
            .latest()?
            .filter(|sample| sample.remaining_validity(now).is_some());
        let clear = depth.as_ref().and_then(|sample| match sample.value {
            ObstacleState::Clear { nearest } => Some(nearest.0),
            _ => None,
        });
        Ok((status.is_some() && depth.is_some() || now >= deadline)
            .then(|| (status.map(|sample| sample.value), clear)))
    })
    .await
}

fn status_description(status: Option<DriveStatus>) -> &'static str {
    status.map_or("No current drive status.", DriveStatus::description)
}

fn travel(before: BodyTruth, after: BodyTruth) -> f64 {
    libm::hypot(
        after.position_m[0] - before.position_m[0],
        after.position_m[1] - before.position_m[1],
    )
}

fn yaw_change(before: BodyTruth, after: BodyTruth) -> f64 {
    let heading =
        |[x, y, z, w]: [f64; 4]| libm::atan2(2. * (w * z + x * y), 1. - 2. * (y * y + z * z));
    let delta = heading(after.rotation_xyzw) - heading(before.rotation_xyzw);
    libm::atan2(libm::sin(delta), libm::cos(delta))
}

fn display_degrees(yaw: f64) -> f64 {
    let degrees = yaw.to_degrees();
    if degrees.abs() < 0.005 { 0.0 } else { degrees }
}
