# Slamtec RPLIDAR A1

The A1M8 assembly models the 70 mm rotary head, offset mounting flange, recessed optical windows, bearing and cable socket.
Its overall envelope is approximately 96.8 × 70.3 × 55 mm and the authored mass is 170 g.
The STEP includes separate solids for the optical head and lower case.
The simulation fixes them into one housing and samples the horizontal plane at the optical height.

A scan runs every 182 ms, approximately the component's 5.5 Hz nominal sweep rate.
It uses the published 0.15–12 m range and draws 0.5 W from the owning System.
The uniform, seeded error envelope uses the published 1% accuracy for targets up to 3 m.
Long-range accuracy, scan strength and the optical error distribution await measured calibration.
The portable bound of 32 simultaneous rays gives 11.25° spacing.
Physical A1 scans have finer angular sampling, serial delivery and motion during a revolution.

See the [A1 specification](https://www.slamtec.com/en/lidar/a1spec) and the [A1M8 mechanical drawing](https://bucket.download.slamtec.com/e9e096e9d9f30205d665260abe2cfb0c2dd62efa/LD108_SLAMTEC_rplidar_datasheet_A1M8_v1.0_en.pdf).
The [perception bench](https://github.com/phoxal/examples/blob/main/perception/range-sensing/README.md) mounts and powers the [Component](component.xml) using the [editable CAD](assets/rplidar-a1.step).
