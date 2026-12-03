# Phoxal Library

The Library contains reusable schema 1 source packages for Phoxal Studio.
Open **Library** in Studio to browse Components, Systems, Behaviors, and Scenes.
Choose **Make Editable Copy** to edit a catalog definition.
Package READMEs document model fidelity, assumptions, and asset provenance.
Powered execution requires Rust tooling and locally available Cargo dependencies.
Keep the catalog reusable by placing test-specific worlds and expected results with their examples.

## Install a snapshot

Use Studio's CLI to install an immutable Library snapshot and search the cache offline.

```sh
phoxal-studio library fetch
phoxal-studio library search "rover" --kind system
```

A Project pins one exact Library tag and commit.
Use `phoxal-studio project fetch` to restore the saved Project's snapshot.
Publishing new definitions or versions uses an ordinary Git tag.

## License

Original Phoxal source code, digital models, and documentation in this repository are available under the [MIT License](LICENSE).
Third-party assets and vendored changes retain the terms recorded in the [third-party notices](NOTICE.md) and their accompanying license files.
Keep the applicable copyright and license notices when redistributing Library files.

## Components and Systems

### Robots

- [Phoxal Robot V1](systems/robots/robot-v1/README.md) and its [hardware parts map](systems/robots/robot-v1/BOM.md)
- [Mobile collector](systems/robots/mobile-collector/README.md)
- [UR5e arm](components/robots/ur5e/README.md)
- [UR5e with electric gripper](systems/robots/ur5e-electric/README.md)
- [UR5e with vacuum tool](systems/robots/ur5e-vacuum/README.md)

### Motion & Mechanics

- [Bench 12 V DC gearmotor](components/motion-and-mechanics/dc-gearmotor/README.md)
- [45 mm passive swivel caster](components/motion-and-mechanics/passive-caster/README.md)
- [Rover chassis](components/motion-and-mechanics/rover-chassis/README.md)
- [Waveshare DDSM115 direct-drive wheel](components/motion-and-mechanics/ddsm115/README.md)
- [SKF 608-2Z/C3 bearing](components/motion-and-mechanics/skf-608-2z/README.md)
- [Yellow TT 1:48 dual-shaft gearmotor](components/motion-and-mechanics/tt-gearmotor/README.md)

### End Effectors

- [Collector arm](components/end-effectors/collector-arm/README.md)
- [Electric parallel-jaw gripper](components/end-effectors/electric-gripper/README.md)
- [Vacuum tool fixture](components/end-effectors/vacuum-gripper/README.md)

### Sensing

- [BNO085 IMU breakout](components/sensing/bno085-imu/README.md)
- [Multiband GNSS antenna](components/sensing/gnss-active-antenna/README.md)
- [OAK-D Lite AF](components/sensing/oak-d-lite-af/README.md)
- [RealSense D435](components/sensing/realsense-d435/README.md)
- [RPLIDAR A1](components/sensing/rplidar-a1/README.md)
- [TFmini-S](components/sensing/tfmini-s/README.md)
- [VL53L1X ToF sensor](components/sensing/vl53l1x/README.md)
- [VL53L5CX multizone ToF sensor](components/sensing/vl53l5cx/README.md)
- [ZED-F9P RTK GNSS board](components/sensing/zed-f9p-rtk/README.md)

### Computing & Communications

- [ESP32-DevKitC V4](components/computing-and-communications/esp32-devkitc-v4/README.md)
- [Jetson Orin Nano](components/computing-and-communications/jetson-orin-nano/README.md)
- [Waveshare AX210](components/computing-and-communications/waveshare-ax210/README.md)
- [Waveshare USB to RS485 adapter](components/computing-and-communications/waveshare-usb-rs485/README.md)

### Power & Safety

- [12 V Battery Pack](components/power-and-safety/battery-pack-12v/README.md)
- [Emergency-stop switch proxy](components/power-and-safety/emergency-stop/README.md)
- [INA226 power monitor](components/power-and-safety/ina226-power-monitor/README.md)
- [Makita BL1860B battery](components/power-and-safety/makita-bl1860b/README.md)
- [Pololu D24V90F5 buck converter](components/power-and-safety/pololu-d24v90f5/README.md)
- [XL4015 adjustable buck converter](components/power-and-safety/xl4015-buck/README.md)

### Lighting & Indicators

- [5 mm blue breadboard LED](components/lighting-and-indicators/blue-led/README.md)
- [Green LED indicator](components/lighting-and-indicators/green-led/README.md)
- [48-LED IR illuminator](components/lighting-and-indicators/ir-illuminator-48/README.md)
- [20 W white work floodlight](components/lighting-and-indicators/worklight-20w/README.md)

### Fixtures & Terrain

- [Dry and wet asphalt test track](components/fixtures-and-terrain/asphalt-test-track/README.md)
- [15° continuous pitch ramp](components/fixtures-and-terrain/continuous-ramp/README.md)
- [Conveyor fixture](components/fixtures-and-terrain/conveyor/README.md)
- [Rigid egg](components/fixtures-and-terrain/egg/README.md)
- [Matte optical reference panel](components/fixtures-and-terrain/optical-test-target/README.md)
- [Perception instrument rail](systems/fixtures-and-terrain/perception-bench/README.md)
- [Vacuum load bench](systems/fixtures-and-terrain/vacuum-load-bench/README.md)
- [Workcell table](components/fixtures-and-terrain/table/README.md)

## Behaviors

- [Battery Reserve](behaviors/battery-reserve/README.md)
- [Blink](behaviors/blink/README.md)
- [Depth Obstacle](behaviors/depth-obstacle/README.md)
- [Differential drive, depth-guided drive, and wheel odometry](behaviors/differential-drive/README.md)
- [Joint Position](behaviors/joint-position/README.md)

## Scenes

- [Packaging bench](scenes/packaging-line/README.md)

## Materials

[Physical material presets](materials/README.md) are available in the material picker for Solids and ground.
The [preset definitions](materials/presets.xml) ship with the Library snapshot.

## Where new files go

Put a reusable System in `systems/<category>/<package>/system.xml`.
Put a reusable Component in `components/<category>/<package>/component.xml`.
Put a reusable Behavior and its Cargo package in `behaviors/<package>/`.
Use the matching category in the definition and add specific search terms in its tags.
For example, a wheel motor belongs in `components/motion-and-mechanics/` and uses the Motion & Mechanics category in Studio.
Put a reusable environment in `scenes/<package>/scene.xml`.
Keep each package’s geometry, source CAD, licenses, and asset provenance with its own files.
Use a local `component.xml` for a System package’s physical parts and capabilities.
Keep a Component’s optional Driver in `driver/` beside its definition.
Put runnable demonstrations and their Scenario programs in [examples/](https://github.com/phoxal/examples/blob/main/README.md).
The macOS bundle includes the same Library package layout for offline use.
