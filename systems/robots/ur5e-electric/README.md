# UR5e with Electric Gripper

The System connects the reusable arm and gripper Components through their published flange mounts.
The arm's Host runs both Drivers, and the arm's modeled Battery supplies both Components.
The System's Controller exposes the arm's `motion` Command and `target` State and the gripper's `grip` Command.
See the [UR5e asset provenance](../../../components/robots/ur5e/assets/provenance.json).

| Quality | Parameters |
| --- | --- |
| Verified | Shared arm visual geometry, axes and nominal source frames from the pinned UR5e source revision |
| Derived | Wrist-to-tool attachment between authored flange frames, with offsets in metres |
| Approximate | Jaw masses, friction and linear control, with 0.035 m of authored travel |
| Unsupported | Hardware payload, tool repeatability and physical calibration |

The [grip Scenario](https://github.com/phoxal/examples/blob/main/robotics/egg-grip/README.md) measures both jaw contacts and sustained lift with the shared Host.
