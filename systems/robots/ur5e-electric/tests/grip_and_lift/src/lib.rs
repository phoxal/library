#![no_std]

extern crate alloc;

use arm::ArmCommand;
use core::time::Duration;
use gripper::GripCommand;
use phoxal::{
    api::{Angle, Displacement, Error},
    port::CommandOut,
    scenario::ScenarioContext,
};

const FINISH_NS: u64 = 2_800_000_000;
const REFRESH_NS: u64 = 20_000_000;

#[phoxal::ports]
pub struct Ports {
    pub motion: CommandOut<ArmCommand>,
    pub grip: CommandOut<GripCommand>,
}

#[phoxal::scenario(ports = Ports)]
async fn grip_and_lift(ctx: ScenarioContext) -> Result<(), Error> {
    let egg = world::body(&["egg"], "egg")?;
    let left = world::body(&["cell", "gripper"], "left")?;
    let right = world::body(&["cell", "gripper"], "right")?;
    let flange = world::body(&["cell", "arm"], "wrist_3")?;
    let mut next_send_at = 0;
    let mut starting_height = None;
    let mut contact = false;
    let mut retained_ticks = 0;
    let (height, lift, step_ns) = ctx
        .wait_for(|boundary| {
            for response in boundary.responses() {
                response.result.as_ref().map_err(|error| *error)?;
            }
            let now = boundary.now_ns();
            if now < FINISH_NS && now >= next_send_at {
                let lift = if now >= 700_000_000 { -0.2 } else { 0. };
                let right_angle = core::f64::consts::FRAC_PI_2;
                let mut ports = world::ports(boundary);
                ports.motion.set_for(
                    ArmCommand::Pose {
                        base: Angle(0.),
                        shoulder: Angle(-right_angle),
                        elbow: Angle(right_angle + lift),
                        wrist_pitch: Angle(-right_angle - lift),
                        wrist_roll: Angle(-right_angle),
                        tool_roll: Angle(0.),
                    },
                    Duration::from_millis(100),
                )?;
                ports.grip.set_for(
                    GripCommand::Close(Displacement(0.028)),
                    Duration::from_millis(150),
                )?;
                next_send_at = now + REFRESH_NS;
            }
            let simultaneous = boundary.touching(egg, left)?.unwrap_or(false)
                & boundary.touching(egg, right)?.unwrap_or(false);
            let egg = boundary.body(egg)?;
            let flange = boundary.body(flange)?;
            let (Some(egg), Some(flange)) = (egg, flange) else {
                return Ok(None);
            };
            let start = *starting_height.get_or_insert(egg.position_m[2]);
            contact |= simultaneous;
            let lift = egg.position_m[2] - start;
            retained_ticks = if simultaneous && lift > 0.025 {
                retained_ticks + 1
            } else {
                0
            };
            Ok((now >= FINISH_NS).then_some((flange.position_m[2], lift, boundary.step_ns())))
        })
        .await?;

    ctx.check(
        "Arm raised its flange",
        height > 1.22,
        &alloc::format!("flange height {height:.4} m"),
    )?;
    ctx.check(
        "Both jaws made physical contact",
        contact,
        "The egg has an active physics contact with each jaw at the same logical tick",
    )?;
    ctx.check(
        "Egg lifted and was retained",
        retained_ticks * step_ns >= 150_000_000,
        &alloc::format!("egg lift {lift:.4} m, {retained_ticks} consecutive retained steps"),
    )
}
