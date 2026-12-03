# Luxonis OAK-D Lite AF

**Phase First.** This is a reusable Phoxal Component from the Robot V1 hardware inventory. The included GLB is an original **simplified dimensional concept model**, not manufacturer CAD. Source orientation: +Z up, +X forward, units m. One convex collider and manually authored mass/inertia are used for stable rigid-body simulation.

| Fidelity | Scope |
| --- | --- |
| Sourced | Luxonis 91 x 28 x 17.5 mm, 61 g, 75 mm stereo baseline, <=5 W. |
| Modeled | RGB and stereo depth share 640 × 360 typed frame ports and use estimated optics in simulation. |
| Approximate | Material contact is assigned as aluminum; internal structures are illustrative and the envelope inertia is a box approximation. |

Manufacturer/reference: https://checkout.luxonis.com/products/oak-d-lite-1

Please do not treat these authored parameters as hardware testing, electronics validation or a wire-level power design.
The [hardware definition](hardware.component.xml) owns the modeled sensor.

## Hardware Driver

Use the integrated Driver on an Ubuntu 24.04 ARM64 Development Host and connect the camera to a dedicated USB port.
Studio fetches the pinned DepthAI source and firmware using the Driver's manifest, then builds them in its offline Linux environment.
The Driver requests the reviewed USB ROM and operating attachments through the same grant and runs camera startup on its worker thread.
It uses the device calibration for RGB and depth aligned to the color camera and publishes capture timestamps with the frames.
Use [Host-local USB review](https://github.com/phoxal/studio/blob/main/docs/WORKBENCH.md#review-a-native-usb-device-on-the-development-host) to approve the camera's boot and operating identities.
Physical streaming, calibration accuracy, and capture latency require a supervised qualification session on the OAK-D Lite.
