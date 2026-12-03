#![no_std]

extern crate alloc;

use core::time::Duration;

use phoxal::{
    api::{AngularVelocity, Error, Velocity},
    capabilities::rotation::EncoderState,
    port::{CommandOut, StateIn},
    scenario::{Body, BodyTruth, ScenarioContext},
};
use phoxal_differential_api::{Drive, Odometry};

#[phoxal::ports]
pub struct Ports {
    pub request: CommandOut<Drive>,
    pub left_encoder: StateIn<EncoderState>,
    pub right_encoder: StateIn<EncoderState>,
    pub estimate: StateIn<Odometry>,
}

#[phoxal::scenario(ports = Ports)]
async fn drive_measured_distance(ctx: ScenarioContext) -> Result<(), Error> {
    const TARGET: f64 = 0.15;
    let chassis = world::body(&["robot", "frame"], "chassis")?;
    ctx.wait_until(Duration::from_millis(200)).await?;
    let (initial, reference) = observe(&ctx, chassis).await?;
    let timeout = ctx.now()? + Duration::from_secs(1);
    drive(&ctx, 0.25, Duration::from_secs(1))?;
    let estimate = ctx
        .wait_for(|boundary| {
            let ports = world::ports(boundary);
            let wheels = ports
                .left_encoder
                .latest()?
                .zip(ports.right_encoder.latest()?)
                .map(|(left, right)| (left.value.velocity.0, right.value.velocity.0));
            let estimate = ports.estimate.latest()?;
            if let Some(sample) = estimate
                && sample.value.x.0 - reference.x.0 >= TARGET
            {
                return Ok(Some(Some((sample.value, wheels))));
            }
            let now = Duration::from_nanos(boundary.now_ns());
            Ok((now >= timeout).then_some(None))
        })
        .await?;
    drive(&ctx, 0., Duration::from_millis(350))?;
    let reached = ctx.body(chassis).await?;
    let traveled = reached.position_m[0] - initial.position_m[0];
    let lateral = reached.position_m[1] - initial.position_m[1];
    ctx.check(
        "Fresh wheel odometry reaches the stopping distance",
        estimate.is_some(),
        &alloc::format!("Requested {TARGET:.3} m from the initial estimate."),
    )?;
    let (estimate, wheels) = estimate.ok_or(Error::Unavailable)?;
    ctx.check(
        "Both wheel encoders report forward motion for their mounted axes",
        wheels.is_some_and(|(left, right)| left > 1.0 && right < -1.0),
        &wheels.map_or_else(
            || "Both encoder readings were not available at the target distance.".into(),
            |(left, right)| alloc::format!("Left {left:.2} rad/s. Right {right:.2} rad/s."),
        ),
    )?;
    let estimated = estimate.x.0 - reference.x.0;
    ctx.check(
        "Chassis motion agrees with wheel odometry",
        traveled > 0.1 && (traveled - estimated).abs() < 0.05 && lateral.abs() < 0.05,
        &alloc::format!(
            "Chassis {:.0} mm forward, {:.0} mm lateral drift. Odometry {:.0} mm.",
            traveled * 1000.,
            lateral.abs() * 1000.,
            estimated * 1000.,
        ),
    )?;
    ctx.wait(Duration::from_millis(270)).await?;
    let (stopped, estimate) = observe(&ctx, chassis).await?;
    let overrun = stopped.position_m[0] - reached.position_m[0];
    let speed = stopped.linear_velocity_m_s;
    ctx.check(
        "Robot settles after the odometry-triggered stop",
        speed[0].abs() < 0.045
            && speed[1].abs() < 0.045
            && estimate.forward.0.abs() < 0.045
            && overrun.abs() < 0.05,
        &alloc::format!(
            "Chassis speed {:.3} m/s, estimated speed {:.3} m/s, overrun {overrun:.3} m.",
            speed[0],
            estimate.forward.0
        ),
    )
}

fn drive(ctx: &ScenarioContext, forward_m_s: f64, lifetime: Duration) -> Result<(), Error> {
    ctx.at_boundary(|boundary| {
        world::ports(boundary).request.set_for(
            Drive {
                forward: Velocity(forward_m_s),
                yaw: AngularVelocity(0.0),
            },
            lifetime,
        )
    })
}

async fn observe(ctx: &ScenarioContext, chassis: Body) -> Result<(BodyTruth, Odometry), Error> {
    ctx.wait_for(|boundary| {
        let body = boundary.body(chassis)?;
        let estimate = world::ports(boundary).estimate.latest()?;
        Ok(body
            .zip(estimate)
            .map(|(body, estimate)| (body, estimate.value)))
    })
    .await
}
