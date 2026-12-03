# Phoxal Robot V1 reference assembly

This **Phase 1 concept** uses a three-wheel rover layout.
The geometry and mounts are suitable for concept simulation.
The saved [Project](project.xml) owns its System, its drive Scenarios and their fixtures.
Create an editable Project from the Library System before changing it.

## Assembly

- Two existing [DDSM115 hub motors](../../../components/motion-and-mechanics/ddsm115/README.md) at the front, retaining their 765 g assembly model, rubber/steel/alloy physical materials, typed motor and encoder, and native Driver behavior.
- One 45 mm [passive swivel caster](../../../components/motion-and-mechanics/passive-caster/README.md) on the rear centerline, using a free swivel and a free wheel axle.
- A 450 × 300 × 65 mm, 1.6 kg [concept chassis](../../../components/motion-and-mechanics/rover-chassis/README.md) shared with Mobile collector.
  The front wheel centerline is 39.65 mm below the chassis center.
  The intended initial Ground placement is 90 mm above the world origin.
- Reusable nested [Makita BL1860B](../../../components/power-and-safety/makita-bl1860b/README.md) battery, [Jetson Orin Nano virtual Host](../../../components/computing-and-communications/jetson-orin-nano/README.md), [OAK-D Lite AF](../../../components/sensing/oak-d-lite-af/README.md), [BNO085](../../../components/sensing/bno085-imu/README.md), [emergency-stop proxy](../../../components/power-and-safety/emergency-stop/README.md), plus AX210, USB–RS485, INA226 and Pololu regulator boards.
- Rigid attachments make these physical children part of one persistent System; they are not independent Scene placements. Internal collision is disabled to avoid the illustrative enclosure overlap falsely repelling assembled rigid parts.

## Runtime and power

The single nested Makita Battery supplies bounded logical-time energy to the System's physical and Computing loads.
Both DDSM115 Drivers use the Jetson virtual Host in simulation.
The authored USB and shared RS485 topology also resolves both physical Drivers to the Jetson Host.
The [Jetson carrier board](https://docs.nvidia.com/jetson/orin-nano-devkit/user-guide/latest/hardware_layout.html#usb-3-2-type-a-ports-mark-6) has four USB Type-A Host ports.
The saved robot routes the RS485 adapter and OAK-D Lite AF to separate authored ports, `jetson.usb` and `jetson.usb_2`.
The integrated OAK-D Lite Driver publishes typed camera frames in simulation and uses the reviewed USB attachment for the physical DepthAI pipeline.
The public `obstacle` port reports the depth classifier's state.
Physical camera streaming and stopping distances remain supervised qualification work. [Luxonis USB deployment guide](https://docs.luxonis.com/hardware/platform/deploy/usb-deployment-guide)
The saved System's two native wheel Drivers have exercised bounded serial access on an emulated ARM64 Host.
The actual USB adapter, wiring and physical stopping behavior still need controlled bench qualification.

Send a continuous `Drive` request to the Controller's `drive_request` port.
[Depth-guided drive](../../../behaviors/differential-drive/README.md#depth-guided-drive) requires fresh clear depth before passing a straight-forward request to Motion, which commands the two wheel Drivers.
When depth reports an obstacle or becomes unavailable, the Behavior requests a bounded brake and requires a new drive request to resume.
Reverse and turning report that the requested movement is outside camera coverage and brake any active drive.
The Controller reports `drive_status`, `obstacle`, `odometry`, and the two read-only states `left_motor.encoder` and `right_motor.encoder`.
The [DDSM115 wheel bench](https://github.com/phoxal/examples/blob/main/hardware-benches/ddsm115-wheel-bench/README.md) provides direct motor diagnostics.
Motion and Odometry link their settings to the installed DDSM115 **Rubber tread** regions.
The left tread resolves to a 50.35 mm radius, and the distance between the two tread centers resolves to 373 mm.
In **Develop**, select either Behavior to see the resolved values and reveal their Solid references in Design.
For physical calibration, apply the same measured effective radius and track width to both Behaviors.
**Manual value** starts from the current design measurement, and a single CLI edit batch can apply matching overrides to both Behaviors.
In [Measured drive](drive_distance.scenario.xml), the freely placed robot drives until its odometry estimates 150 mm of travel.
The Scenario checks both encoder directions, chassis displacement against the estimate, and settling after the stop command.
[Depth-guided stop](depth_stop.scenario.xml) uses one drive request and verifies that fresh near depth stops the chassis before that request expires.
[Forward camera coverage](drive_envelope.scenario.xml) checks that clear front depth admits straight-forward motion, holds reverse and in-place turns, and stops an active drive when it receives a turning request.
[Narrow obstacle](narrow_obstacle.scenario.xml) and [Obstacle at the view boundary](partial_obstacle.scenario.xml) use a 4 mm post to check depth detection and verify that the rover holds when the post is within the forward stop threshold.
The simulated depth check covers the monitored central region.
Physical odometry accuracy and perception-driven stopping remain open.

The 5V Pololu converter is included as mechanical inventory only. It does **not** power the Jetson Developer Kit's nominal 19V DC jack. A fully charged 5S lithium pack can exceed nominal 18V. Real power conversion, cut-off and fuse ratings require electrical design and testing.
The red mushroom head is a momentary simulation proxy. Physical operation requires a verified latching emergency-stop circuit.

The second-phase lights, ToF sensors and GNSS equipment are available in the Library, but are intentionally **not** placed before there is a verified chassis layout. See the [inventory-to-library table](BOM.md) for what is modeled, approximate and unsupported.

| Fidelity | Simulation support |
| --- | --- |
| Sourced | Two existing DDSM115 hub motors and first-phase purchased/planned components from the inventory. |
| Approximate | Chassis, attachment frames and rear swivel caster use estimated dimensions and properties. |
| Still to qualify | Physical navigation and stopping, measured odometry accuracy, actual wiring, and the final mass distribution. |
