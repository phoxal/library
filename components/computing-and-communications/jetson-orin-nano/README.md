# NVIDIA Jetson Orin Nano 8GB Developer Kit

**Phase First.** This is a reusable Phoxal Component from the Robot V1 hardware inventory. The included GLB is an original **simplified dimensional concept model**, not manufacturer CAD. Source orientation: +Z up, +X forward, units m. One convex collider and manually authored mass/inertia are used for stable rigid-body simulation.

| Fidelity | Scope |
| --- | --- |
| Sourced | NVIDIA specifies a 100 x 79 mm carrier and supplied 19 V adapter. |
| Approximate | Virtual Host is explicit but not GPU, CPU, I/O, CUDA or thermal emulation. |
| Approximate | Material contact is assigned as fr4; internal structures are illustrative and the envelope inertia is a box approximation. |

Manufacturer/reference: https://docs.nvidia.com/jetson/orin-nano-devkit/user-guide/latest/hardware_layout.html

Please do not treat these authored parameters as hardware testing, electronics validation or a wire-level power design. If an actual sensor or Host exists, it is explicitly declared in [component.xml](component.xml); otherwise the package is deliberately mechanical-only.
