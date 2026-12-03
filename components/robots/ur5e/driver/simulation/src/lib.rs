#![no_std]
//! Six-axis feedback for the UR5e model's local Joints.

use core::{mem::discriminant, time::Duration};
use phoxal::{
    api::{AngularVelocity, Error, Torque},
    driver::{Context, Level},
    physical::{RotationalActuation, RotationalEncoder, Validity},
    simulation::Provider,
};
use phoxal_review_arm::{ArmCommand, ArmTarget, Ports};

mod model;

const HOME: [f64; 6] = [
    0.,
    -core::f64::consts::FRAC_PI_2,
    core::f64::consts::FRAC_PI_2,
    -core::f64::consts::FRAC_PI_2,
    -core::f64::consts::FRAC_PI_2,
    0.,
];
const MAX_JOG_RATE: f64 = 0.3;
const MAX_ANGLE: f64 = 2.75;
const TARGET_FRESHNESS: Duration = Duration::from_millis(60);
const JOINTS: [&str; 6] = [
    "base_pan",
    "shoulder_lift",
    "elbow",
    "wrist_pitch",
    "wrist_roll",
    "tool_roll",
];

#[derive(Default)]
enum Motion {
    #[default]
    Demo,
    Hold,
    Jog([f64; 6]),
    Pose([f64; 6]),
}

impl Motion {
    fn from_command(command: ArmCommand) -> Self {
        let (motion, axes, limit) = match command {
            ArmCommand::Jog {
                base,
                shoulder,
                elbow,
                wrist_pitch,
                wrist_roll,
                tool_roll,
            } => {
                let axes = [
                    base.0,
                    shoulder.0,
                    elbow.0,
                    wrist_pitch.0,
                    wrist_roll.0,
                    tool_roll.0,
                ];
                (Self::Jog(axes), axes, MAX_JOG_RATE)
            }
            ArmCommand::Pose {
                base,
                shoulder,
                elbow,
                wrist_pitch,
                wrist_roll,
                tool_roll,
            } => {
                let axes = [
                    base.0,
                    shoulder.0,
                    elbow.0,
                    wrist_pitch.0,
                    wrist_roll.0,
                    tool_roll.0,
                ];
                (Self::Pose(axes), axes, MAX_ANGLE)
            }
            ArmCommand::Release => return Self::Hold,
        };
        if axes.iter().all(|value| (-limit..=limit).contains(value)) {
            motion
        } else {
            Self::Hold
        }
    }
}

#[derive(Default)]
struct Feedback {
    motion: Motion,
    previous: Option<(u64, [f64; 6])>,
    setpoints: [f64; 6],
    target: [f64; 6],
    demo_started: Option<u64>,
    previous_ns: u64,
    encoder_gap: Option<Duration>,
}

pub struct Simulation {
    ports: Ports,
    feedback: Feedback,
}

impl Provider for Simulation {
    type Ports = Ports;
    type Settings = ();

    fn new(ports: Ports, _: ()) -> Result<Self, Error> {
        Ok(Self {
            ports,
            feedback: Feedback::default(),
        })
    }

    fn tick(&mut self, context: &mut Context<'_>) -> Result<(), Error> {
        let now_ns = context.now_ns();
        let now = Duration::from_nanos(now_ns);
        let command = self.ports.motion.latest()?;
        let feedback = &mut self.feedback;
        let samples = JOINTS.map(|joint| RotationalEncoder::binding(joint).read(context));
        if samples.iter().any(|sample| {
            sample.validity != Validity::Fresh
                || sample.valid_until_ns <= now_ns
                || sample.value.is_none_or(|angle| !angle.0.is_finite())
        }) {
            feedback.previous = None;
            feedback.encoder_gap = Some(now);
            if command.is_some() || !matches!(feedback.motion, Motion::Demo) {
                feedback.motion = Motion::Hold;
            }
            return self.ports.target.publish_for(
                ArmTarget {
                    base: AngularVelocity(0.),
                },
                TARGET_FRESHNESS,
            );
        }
        let sampled_at = samples[0].sampled_at_ns;
        let encoder_deadline = samples
            .iter()
            .map(|sample| sample.valid_until_ns)
            .fold(u64::MAX, u64::min);
        let mut deadline = Duration::from_nanos(encoder_deadline);
        let motion = match command {
            Some(command)
                if now < command.valid_until()
                    && feedback
                        .encoder_gap
                        .is_none_or(|gap| command.published_at() > gap) =>
            {
                let motion = Motion::from_command(command.value);
                if matches!(motion, Motion::Jog(_) | Motion::Pose(_)) {
                    deadline = deadline.min(command.valid_until());
                }
                motion
            }
            None if matches!(feedback.motion, Motion::Demo) => Motion::Demo,
            _ => Motion::Hold,
        };

        let measured = samples.map(|sample| sample.value.unwrap().0);
        let mut velocity = [0.; 6];
        if let Some((previous_at, previous)) = feedback.previous
            && sampled_at > previous_at
        {
            let dt = (sampled_at - previous_at) as f64 / 1e9;
            velocity = core::array::from_fn(|i| (measured[i] - previous[i]) / dt);
        }
        if feedback.previous.is_none() || discriminant(&motion) != discriminant(&feedback.motion) {
            feedback.target = measured;
            feedback.setpoints = measured;
            feedback.previous_ns = now_ns;
            if matches!(motion, Motion::Hold) && !matches!(feedback.motion, Motion::Hold) {
                context.log(
                    Level::Info,
                    "Manual control released; holding pose. Reset restarts the demo",
                )?;
            }
        }
        feedback.previous = Some((sampled_at, measured));
        feedback.motion = motion;
        let dt = (now_ns.saturating_sub(feedback.previous_ns) as f64 / 1e9).min(0.05);
        feedback.previous_ns = now_ns;

        let base = match feedback.motion {
            Motion::Jog(rates) => {
                for (target, rate) in feedback.target.iter_mut().zip(rates) {
                    *target = (*target + rate * dt).clamp(-MAX_ANGLE, MAX_ANGLE);
                }
                rates[0]
            }
            Motion::Pose(angles) => {
                feedback.target = angles;
                0.
            }
            Motion::Demo => {
                let start = *feedback.demo_started.get_or_insert(now_ns);
                let t = now_ns.saturating_sub(start) as f64 / 1e9;
                let wave = libm::sin(t * 0.4);
                let amplitude = [0.35, 0.12, -0.18, 0.12, 0.15, 0.25];
                feedback.target = core::array::from_fn(|i| HOME[i] + amplitude[i] * wave);
                0.
            }
            Motion::Hold => 0.,
        };
        // This model is an upright, fixed-base bench fixture in the Scene's standard gravity.
        let compensation = gravity_compensation(measured, [0., 0., -9.80665]);
        let tuning = [
            (30.0, 4.0, 150.0),
            (100.0, 3.0, 150.0),
            (60.0, 2.0, 150.0),
            (6.0, 0.15, 28.0),
            (4.0, 0.08, 28.0),
            (0.5, 0.01, 28.0),
        ];
        let step = MAX_JOG_RATE * dt;
        for (i, joint) in JOINTS.into_iter().enumerate() {
            feedback.setpoints[i] +=
                (feedback.target[i] - feedback.setpoints[i]).clamp(-step, step);
            let (kp, kd, limit) = tuning[i];
            let effort =
                compensation[i] + kp * (feedback.setpoints[i] - measured[i]) - kd * velocity[i];
            RotationalActuation::binding(joint).request_torque_until(
                context,
                Torque(effort.clamp(-limit, limit)),
                deadline,
            )?;
        }
        self.ports.target.publish_for(
            ArmTarget {
                base: AngularVelocity(base),
            },
            TARGET_FRESHNESS.min(deadline - now),
        )
    }
}

type V = [f64; 3];
type M = [[f64; 3]; 3];
fn add(a: V, b: V) -> V {
    core::array::from_fn(|i| a[i] + b[i])
}
fn sub(a: V, b: V) -> V {
    core::array::from_fn(|i| a[i] - b[i])
}
fn mv(a: M, b: V) -> V {
    core::array::from_fn(|i| (0..3).map(|j| a[i][j] * b[j]).sum())
}
fn mm(a: M, b: M) -> M {
    core::array::from_fn(|i| core::array::from_fn(|j| (0..3).map(|k| a[i][k] * b[k][j]).sum()))
}
fn cross(a: V, b: V) -> V {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn gravity_compensation(q: [f64; 6], gravity: V) -> [f64; 6] {
    let mut rotation = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
    let mut position = [0.; 3];
    let mut origins = [[0.; 3]; 6];
    let mut axes = [[0.; 3]; 6];
    let mut centers = [[0.; 3]; 6];
    for i in 0..6 {
        position = add(position, mv(rotation, model::ORIGINS[i]));
        rotation = mm(rotation, model::ROTATIONS[i]);
        origins[i] = position;
        axes[i] = mv(rotation, [0., 0., 1.]);
        let (s, c) = (libm::sin(q[i]), libm::cos(q[i]));
        rotation = mm(rotation, [[c, -s, 0.], [s, c, 0.], [0., 0., 1.]]);
        centers[i] = add(position, mv(rotation, model::CENTERS[i]));
    }
    core::array::from_fn(|i| {
        let mut result = 0.;
        for (j, center) in centers.iter().enumerate().skip(i) {
            let moment = cross(
                sub(*center, origins[i]),
                gravity.map(|v| v * model::MASSES[j]),
            );
            result -= (0..3).map(|k| axes[i][k] * moment[k]).sum::<f64>();
        }
        result
    })
}
