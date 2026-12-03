# UR5e with Vacuum Gripper

The System attaches the reusable UR5e and vacuum-tool Components through their flange mounts.
The arm's Host and modeled Battery serve both Components.
The System's Controller exposes the arm Driver's `motion` Command and `target` State and the gripper's `vacuum.set` Command and `vacuum.grip` State.
The cup's typed grip contract uses the built-in simulation model. [Vacuum Tool Fixture](../../../components/end-effectors/vacuum-gripper/README.md)
See the [UR5e asset provenance](../../../components/robots/ur5e/assets/provenance.json).

| Quality | Parameters |
| --- | --- |
| Verified | Shared arm visual geometry, axes and nominal source frames from the pinned UR5e source revision |
| Derived | Flange transform from the published Component frames, with translations in metres |
| Approximate | Nominal 50 mm cup and rigid material, contact-based suction and bounded retention |
| Unsupported | Airflow, pressure, cup compliance and physical calibration |

The [Vacuum pick and transfer Scenario](vacuum-transfer.scenario.xml) drives the arm and the mounted tool through the public Controller.
It checks physical contact, tool clearance, puck motion, and settling inside the tray alongside the typed grip state.
See the [example instructions](https://github.com/phoxal/examples/blob/main/robotics/vacuum-transfer/README.md).
