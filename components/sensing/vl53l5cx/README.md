# ST VL53L5CX multizone ToF breakout

This Component represents a part from the Robot V1 hardware inventory.
Its original GLB is a simplified dimensional model, with +Z up, +X forward and metres as source units.
A convex collider and manually authored mass and inertia define the rigid-body model.

| Fidelity | Scope |
| --- | --- |
| Sourced | ST VL53L5CX can measure 8x8 zones at about 15 Hz and up to 4 m. |
| Approximate | Typed depth camera grid proxies 64 ToF zones, NOT firmware histograms, multipath or multitarget. Different model than VL53L1X. |
| Approximate | Material contact is assigned as fr4; internal structures are illustrative and the envelope inertia is a box approximation. |

Manufacturer/reference: https://www.st.com/en/imaging-and-photonics-solutions/vl53l5cx

The [Component source](component.xml) declares a modeled 8×8 depth Camera on the housing.
Place the Component in a System to supply the sensor during simulation.
