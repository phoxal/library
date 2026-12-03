# ST VL53L1X ToF sensor breakout

This Component represents a part from the Robot V1 hardware inventory.
Its original GLB is a simplified dimensional model, with +Z up, +X forward and metres as source units.
A convex collider and manually authored mass and inertia define the rigid-body model.

| Fidelity | Scope |
| --- | --- |
| Sourced | ST VL53L1X, single-zone ranging up to 4 m at up to 50 Hz. |
| Approximate | One typed ray instead of full 27-degree cone; proxy error 3 cm plus 2 percent. Generic breakout size and power. |
| Approximate | Material contact is assigned as fr4; internal structures are illustrative and the envelope inertia is a box approximation. |

Manufacturer/reference: https://www.st.com/en/imaging-and-photonics-solutions/vl53l1x

The [Component source](component.xml) declares a modeled single-zone Range Sensor on the housing.
Place the Component in a System to supply the sensor during simulation.
