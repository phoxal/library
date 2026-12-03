# Collector arm

The [arm Component](component.xml) mounts a 125 mm radius swing link and the Library vacuum tool on the vertical shaft of the Bench 12 V DC Gearmotor.
The motor housing is the mounting datum.
The tool cup faces down, and the shaft, link, and tool move together about the motor axis.
The containing System supplies power, the Host, and the Joint Position Behavior.

The [shoulder bench](https://github.com/phoxal/examples/blob/main/robotics/collector-shoulder/README.md) measures signed positions and command expiry.
The [Mobile collector](../../../systems/robots/mobile-collector/README.md) adds the same arm to Robot V1 and verifies pickup and delivery after a depth stop.
The link is a printable geometry prototype.
Mounting hardware, electrical integration, and physical calibration remain open.
