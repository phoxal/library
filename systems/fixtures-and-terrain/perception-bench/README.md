# Perception bench instruments

A slotted aluminum rail and four fixtures mount two [TFmini-S](../../../components/sensing/tfmini-s/README.md) units, one [RPLIDAR A1](../../../components/sensing/rplidar-a1/README.md) and one [D435](../../../components/sensing/realsense-d435/README.md).
All four use a nominal 5 V bench supply.
Each instrument is a linked Library System with an explicit mounting frame and supply assignment.
The forward TFmini-S and the D435 depth stream have their optical origins on the reference measurement plane.
The second TFmini-S faces the mounting fixture, which is inside its blind zone, so its fresh reading has no return.

Open both [Scenes](https://github.com/phoxal/examples/blob/main/perception/range-sensing/README.md) for the 2 m and [near-limit cases](https://github.com/phoxal/examples/blob/main/perception/camera-inspection/README.md).
The [mounting rail STEP](assets/support.step) is editable.
The component, rail and reference panel models were generated with CadQuery 2.6.1.
If geometry changes, use **Edit Attachment** on the assembly to review and apply the four mounts.
