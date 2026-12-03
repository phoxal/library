# Bench 12 V DC Gearmotor

Attach the housing mount to a bracket and the moving output mount to the load inside a parent System.
The parent System supplies battery power and a Computing Host.
Send a continuous `SetVelocity` on `motor.velocity` and read signed shaft position and angular velocity from `encoder.state`.
Both ports address the same shaft Joint and use the same positive direction.
A valid zero-speed request brakes the shaft, subject to the 0.24 N·m effort and 4 W power limits.
After the command expires, the modeled passive brake supplies damping.
Use the [Joint Position Behavior](../../../behaviors/joint-position/README.md) to position a loaded mechanism using fresh feedback.
The [collector shoulder bench](https://github.com/phoxal/examples/blob/main/robotics/collector-shoulder/README.md) exercises both ports with the vacuum tool mounted on the link.
The hardware package reports `Unavailable` until a physical actuator and Encoder adapter is supplied.

| Quality | Parameters |
| --- | --- |
| Derived | Body-local mounting offsets from nominal dimensions |
| Approximate | Generic 38 mm housing, inertia, 0.24 N m and 16 rad/s envelope, 12 V bounded power |
| Unsupported | Manufacturer torque-speed curve, electrical or thermal transients, backlash and hardware calibration |
