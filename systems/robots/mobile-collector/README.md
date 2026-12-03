# Mobile collector

The [Project](project.xml) adds a [swing arm](../../../components/end-effectors/collector-arm/README.md), 45 mm [vertical lift](lift/component.xml), and [receiving tray](tray/component.xml) to Robot V1.
The two Systems use the same [chassis](../../../components/motion-and-mechanics/rover-chassis/README.md) and [rear swivel caster](../../../components/motion-and-mechanics/passive-caster/README.md).
Motion and Odometry resolve their 50.35 mm wheel radius and 373 mm track width from the mounted DDSM115 tread regions, using the same measurement approach as [Robot V1](../robot-v1/README.md#runtime-and-power).
Apply any measured effective radius or track width to both Behaviors when calibrating the physical rover.
The camera and depth guard stop the rover before the arm can reach the pickup station.
The collector renews zero wheel velocity for up to 10 seconds after the stop to hold position through the transfer.

In Studio, open the Project or make an editable copy using **Library → Systems → Mobile collector → Create Project from System**.
In Design, open the **Mobile collector** menu beside **System Assembly** and choose **Related Scenarios → Collect and deliver**.
Choose **Run Test → Run in Viewport** and expand **Test results**.

The [Collection Behavior](behaviors/collection/behavior.xml) owns the actuators after a single typed `Start` request on the public `collect` port.
It raises and stows the arm, sends a bounded drive request, and requires a fresh depth stop in the configured station travel window before lowering the cup.
It uses fresh encoder and grip feedback during transfer and confirms delivery from the measured load on the tray floor after release.
The release target is calibrated to the center of the tray for this assembly.
The tray Sensor reports occupied above 0.18 N of downward contact force, preserving the original sample time and validity.
The lift publishes measured position through the encoder and limits simulated motor effort to a current target and a fresh sample.

The Controller reports progress and terminal outcomes on `collection_status`.
`Start` is accepted while idle and `Abort` stops the active sequence.
**Recovery required** means the puck may still be held.
The Behavior stops renewing the arm and vacuum commands, so treat the pickup area as active until the grip and payload are clear.
After clearing the pickup area, send `Reset` once current readings confirm that the base is stationary, the grip is released, and the tray is empty.
All three readings must come from after the previous collection ended.
A new collection requires a separate `Start`.

The [Scenario](transfer.scenario.xml) submits one request and independently measures stopping, physical cup contact, tire support and chassis tilt with the puck held, rim clearance, and settling inside the tray.
Run it from the checkout with the CLI.

```sh
phoxal-studio test library/systems/robots/mobile-collector/transfer.scenario.xml \
  --seed 1 --seed 7 --report /tmp/mobile-collector-report.json
```

The [Abort a loaded pickup Scenario](abort-loaded-pickup.scenario.xml) interrupts the simulated rover after the cup lifts the puck.
It checks the reported recovery state, refusal to restart, and explicit return to Idle.
The [Grip loss during pickup Scenario](lose-grip.scenario.xml) applies a brief load after the cup lifts the puck, then verifies that the grip fails, the rover stays at the station, and the tray remains clear.
Open either Scenario from **Related Scenarios** in Studio.

The current station uses an authored straight approach and a known side pickup geometry.
Physical station guidance, lift and tray sensor Drivers, and measured actuator calibration remain open.
