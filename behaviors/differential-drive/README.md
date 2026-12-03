# Differential drive and wheel odometry

Connect [Motion](motion/behavior.xml) to two `motor.velocity` inputs and [Odometry](odometry/behavior.xml) to their corresponding `encoder.state` outputs.
Set the effective tread radius and track width for the assembled System.
Set the forward direction of each wheel for its installed axle orientation.
The defaults use a positive left wheel and a reversed right wheel.

Motion converts a body velocity and yaw rate into two wheel speeds.
It scales both speeds together at the configured limit and preserves the incoming command deadline.

### Depth-guided drive

Connect [Depth Obstacle](../depth-obstacle/README.md) to `obstacle` on [Depth-guided drive](depth-guided/behavior.xml).
Route the operator or mission's continuous `Drive` request to `request`, then connect the Behavior's `drive` output to Motion.
Use the camera's placement and a measured stopping distance to choose the obstacle threshold on Depth Obstacle.

A straight-forward drive request is admitted only with a fresh clear estimate.
The forward-facing depth input covers straight motion along the camera's viewing corridor.
Reverse reports `ReverseOutsideCoverage`, and a turn in place or while driving reports `TurnOutsideCoverage`.
An unsupported direction stops an active drive and requires a newer request before straight motion can resume.
Each resulting motion command expires at the earliest of the request deadline, the depth estimate deadline, and 30 ms after the Behavior evaluates it.
An obstacle or unavailable depth stops an active drive, and a request blocked for either reason cannot resume when the view clears.
Issue a new request to resume.
Request expiry also stops an active drive.
The Behavior renews zero velocity for `brake_hold`, which defaults to 0.35 s.
Set the hold to suit the measured stopping time of the installed drive.

Use `status` to see why the Behavior is holding motion.
`Driving` reports a staged command.
Use odometry or chassis measurements to confirm the robot's motion and stop.
Use this Behavior for the sampled region reported by Depth Obstacle and qualify the resulting stopping distance on the assembled robot.

### Odometry

Odometry aligns samples captured within 10 ms of one another to the earlier capture.
It projects the later angle backward over that interval using the measured angular velocity, assuming approximately constant speed over the skew.
The estimate carries the earlier capture time and expires at the earliest of both encoder deadlines and 35 ms from integration.
Expired, future-dated or excessively skewed samples produce no new estimate.
An observation gap large enough to hide half a turn at the configured maximum wheel speed faults the estimate.

See the [Differential Drive examples](https://github.com/phoxal/examples/blob/main/robotics/differential-drive/README.md) and Robot V1's [Measured drive](../../systems/robots/robot-v1/drive_distance.scenario.xml) and [Depth-guided stop](../../systems/robots/robot-v1/depth_stop.scenario.xml) Scenarios.
