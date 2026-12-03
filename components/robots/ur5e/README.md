# UR5e arm

Seven visual link GLBs from the pinned upstream revision in [asset provenance](assets/provenance.json).
The arm owns six rotational Joints and their typed Actuation and Encoder configurations directly.
The tool flange is published on Wrist 3.

| Quality | Parameters |
| --- | --- |
| Verified | Upstream mesh identity, nominal Joint origins, axes and link dimensions in metres |
| Derived | Body poses, centres of mass and rotated inertia tensors with one rigid body per link |
| Approximate | 4 kg base, convex hull contact, ±2.8 rad exercise limits, PD control and simulated torque, power and supply limits |
| Unsupported | Production servos, collision skins, payload ratings, inverse kinematics and physical calibration |

The simulation Driver starts with a slow six-axis sweep and accepts continuous `Jog`, `Pose`, and `Release` commands on its `motion` port.
Releasing control or allowing a motion command to expire holds the latest measured pose.
Reset restarts the sweep.
The `target` State port reports the requested base jog rate and reads zero while holding or moving to a pose.
The hardware package reports `Unavailable` because this model has no physical servo connection or calibration.
The [workcell example](https://github.com/phoxal/examples/blob/main/robotics/ur5e-workcell/README.md) exercises jog and release through the typed ports.
