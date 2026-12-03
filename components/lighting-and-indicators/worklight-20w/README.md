# 20 W IP65 white work floodlight

This reusable Component models a floodlight from the Robot V1 hardware inventory.
The original GLB is a simplified dimensional concept model in meters with +Z up and +X forward.
Rigid-body simulation uses one convex collider and authored mass and inertia.

The Driver exposes `light.set` using the SDK's `LightServer` port group.
Connect a `LightClient` and call `set_for(SetLight { on: true, effect_ms: 60 }, Duration::from_millis(60))` on its Command output to request light for 60 ms of logical time.
Refresh the Command to keep the light on.
The simulated light starts off, updates every 10 ms and turns off as soon as it ticks without a valid on Command.
Place it in a System with a Computing Host and a power supply.
The hardware package returns `Error::Unavailable` because this Component has no physical output implementation.

| Fidelity | Scope |
| --- | --- |
| Sourced | User plans three 20 W white floodlights, IP65, approximately 6500 K. |
| Approximate | The beam optics, dimensions, mass and intensity are estimates. |
| Approximate | The housing uses estimated aluminum contact properties, illustrative interior geometry and a box inertia approximation. |

See [component.xml](component.xml) for the authored beam and power model.
