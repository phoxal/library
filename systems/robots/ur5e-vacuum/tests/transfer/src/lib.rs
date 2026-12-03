#![no_std]

extern crate alloc;

use arm::ArmCommand;
use core::{f64::consts::FRAC_PI_2, time::Duration};
use phoxal::{
    api::{Angle, Error},
    capabilities::vacuum::{GripState, SetVacuum, VacuumClient},
    port::CommandOut,
    scenario::ScenarioContext,
};

const ENGAGE_AT: u64 = 500_000_000;
const APPROACH_AT: u64 = 900_000_000;
const LIFT_AT: u64 = 1_800_000_000;
const SWING_AT: u64 = 2_900_000_000;
const LOWER_AT: u64 = 4_300_000_000;
const RELEASE_AT: u64 = 5_500_000_000;
const RETRACT_AT: u64 = 5_900_000_000;
const FINISH_AT: u64 = 6_700_000_000;

#[phoxal::ports]
pub struct Ports {
    pub motion: CommandOut<ArmCommand>,
    pub vacuum: VacuumClient,
}

#[phoxal::scenario(ports = Ports)]
async fn vacuum_transfer(ctx: ScenarioContext) -> Result<(), Error> {
    let payload = world::body(&["payload"], "puck")?;
    let cup = world::body(&["cell", "gripper"], "tool")?;
    let tray = world::body(&["tray"], "floor")?;
    let initial = ctx.body(payload).await?;
    let mut next_command = 0;
    let mut previous_boundary = 0;
    let mut engaged_in_air = false;
    let mut held_in_air = false;
    let mut contacted_at = None;
    let mut held_at = None;
    let mut lifted_m: f64 = 0.;
    let mut carried_m: f64 = 0.;
    let mut latest_grip = None;
    let mut release_requested_at = None;
    let mut grip_at_release = None;
    let mut release_delay = None;

    let (end, floor, tool, settled_on_floor, final_grip) = ctx
        .wait_for(|boundary| {
            let now = boundary.now_ns();
            let previous = core::mem::replace(&mut previous_boundary, now);
            let reached = |time| previous < time && now >= time;
            for response in boundary.responses() {
                response.result.as_ref().map_err(|error| *error)?;
            }
            let mut ports = world::ports(boundary);
            let grip_sample = ports.vacuum.grip.latest()?;
            let grip = grip_sample.as_ref().map(|sample| sample.value);
            if let Some(sample) = &grip_sample {
                latest_grip = Some((sample.value, sample.published_at));
            }
            let recent_grip = latest_grip
                .filter(|(_, published_at)| {
                    Duration::from_nanos(now).saturating_sub(*published_at)
                        <= Duration::from_millis(30)
                })
                .map(|(value, _)| value);
            let mut vacuum_request = None;
            if now >= next_command && now < FINISH_AT {
                let base = if now >= SWING_AT { 0.45 } else { 0. };
                let elbow = if now < APPROACH_AT {
                    -0.105
                } else if (LOWER_AT..RETRACT_AT).contains(&now) {
                    -0.15
                } else if now >= LIFT_AT {
                    -0.3
                } else {
                    0.025
                };
                ports.motion.set_for(
                    ArmCommand::Pose {
                        base: Angle(base),
                        shoulder: Angle(-FRAC_PI_2),
                        elbow: Angle(FRAC_PI_2 + elbow),
                        wrist_pitch: Angle(-FRAC_PI_2 - elbow),
                        wrist_roll: Angle(-FRAC_PI_2),
                        tool_roll: Angle(0.),
                    },
                    Duration::from_millis(100),
                )?;
                vacuum_request = Some(now >= ENGAGE_AT && release_requested_at.is_none());
                next_command = now + 20_000_000;
            }
            if now >= RELEASE_AT
                && release_requested_at.is_none()
                && (grip.is_some() || now >= RELEASE_AT + 50_000_000)
            {
                release_requested_at = Some(Duration::from_nanos(now));
                grip_at_release = grip;
                vacuum_request = Some(false);
            }
            if let Some(engaged) = vacuum_request {
                ports
                    .vacuum
                    .set
                    .set_for(SetVacuum { engaged }, Duration::from_millis(150))?;
            }
            let contact = boundary.touching(payload, cup)?;
            if (ENGAGE_AT..APPROACH_AT).contains(&now) {
                engaged_in_air |= contact == Some(false) && grip == Some(GripState::Engaging);
                held_in_air |= grip == Some(GripState::Holding);
            }
            if (APPROACH_AT..LIFT_AT).contains(&now) && contact == Some(true) {
                contacted_at.get_or_insert(now);
            }
            if grip == Some(GripState::Holding) && now < RELEASE_AT {
                held_at.get_or_insert(now);
                if let Some(puck) = boundary.body(payload)? {
                    lifted_m = lifted_m.max(puck.position_m[2] - initial.position_m[2]);
                    carried_m = carried_m.max((puck.position_m[1] - initial.position_m[1]).abs());
                }
            }
            if let Some(requested_at) = release_requested_at
                && let Some(sample) = grip_sample
                && sample.value == GripState::Released
                && sample.published_at >= requested_at
            {
                release_delay.get_or_insert(Duration::from_nanos(now) - requested_at);
            }
            if reached(APPROACH_AT) {
                let free_air = engaged_in_air && !held_in_air;
                boundary.check(
                    "Vacuum waits for physical contact",
                    free_air,
                    if free_air {
                        "The cup reported Engaging in free air with no grip formed."
                    } else {
                        "Expected Engaging with no contact and no Holding state before approach."
                    },
                )?;
            }
            if reached(LIFT_AT) {
                let grip_delay = contacted_at
                    .zip(held_at)
                    .and_then(|(contact, hold)| hold.checked_sub(contact));
                boundary.check(
                    "The cup grips the puck after contact",
                    grip_delay.is_some_and(|delay| (20_000_000..150_000_000).contains(&delay)),
                    &grip_delay.map_or_else(
                        || "No grip was observed after contact.".into(),
                        |ns| {
                            alloc::format!(
                                "The cup reported Holding {} ms after contact.",
                                ns / 1_000_000
                            )
                        },
                    ),
                )?;
            }
            if reached(RELEASE_AT) {
                boundary.check(
                    "The arm lifts and carries the puck",
                    lifted_m > 0.07 && carried_m > 0.13,
                    &alloc::format!(
                        "Lift {:.0} mm. Horizontal transfer {:.0} mm while holding.",
                        lifted_m * 1000.,
                        carried_m * 1000.,
                    ),
                )?;
            }
            if now < FINISH_AT {
                return Ok(None);
            }
            let (Some(puck), Some(floor), Some(tool)) = (
                boundary.body(payload)?,
                boundary.body(tray)?,
                boundary.body(cup)?,
            ) else {
                return Ok(None);
            };
            Ok(Some((
                puck,
                floor,
                tool,
                boundary.touching(payload, tray)?,
                recent_grip,
            )))
        })
        .await?;

    let [x, y, z] = end.position_m;
    let [tx, ty, tz] = floor.position_m;
    let [vx, vy, vz] = end.linear_velocity_m_s;
    let cup_clearance = tool.position_m[2] - z;
    let maximum_settled_speed = 0.01;
    let speed_squared = vx * vx + vy * vy + vz * vz;
    let release_detail = match (grip_at_release, release_delay) {
        (Some(GripState::Holding), Some(delay)) => {
            alloc::format!("Release observed after {} ms.", delay.as_millis())
        }
        (Some(GripState::Holding), None) => {
            "No Released state was observed after the request.".into()
        }
        (Some(state), _) => alloc::format!("The cup reported {state:?} at the release request."),
        (None, _) => "No fresh grip state arrived before the release request.".into(),
    };
    ctx.check(
        "The puck is released and settles inside the tray",
        grip_at_release == Some(GripState::Holding)
            && release_delay.is_some_and(|delay| delay <= Duration::from_millis(150))
            && final_grip == Some(GripState::Released)
            && settled_on_floor == Some(true)
            && (x - tx).abs() < 0.046
            && (y - ty).abs() < 0.046
            && (z - tz - 0.027).abs() < 0.005
            && cup_clearance > 0.08
            && speed_squared < maximum_settled_speed * maximum_settled_speed,
        &alloc::format!(
            "{release_detail} Puck offset from tray centre ({:.0}, {:.0}) mm.",
            (x - tx) * 1000.,
            (y - ty) * 1000.,
        ),
    )
}
