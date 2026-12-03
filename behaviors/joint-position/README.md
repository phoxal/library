# Joint position

This Behavior positions a single rotational joint through its Motor and Encoder ports.
Connect `motor.velocity` to the Motor and `encoder.state` to the Encoder for the same joint, with matching positive directions.
Send an `Angle` in radians on `target` using a continuous command with a finite duration.

Set `gain_per_s`, `maximum_speed` in radians per second, `minimum_position` and `maximum_position` in radians, and `maximum_feedback_age_ns` in the host System.
Use a gain and speed appropriate to the joint, and an Encoder age no greater than the Encoder's own freshness window.
The joint must have a signed position coordinate on one non-wrapping interval strictly inside −π and π.

When a fresh Encoder sample arrives, the Behavior uses its position to compute a bounded velocity for the current target.
Each velocity command expires at the earliest of the target deadline, the Encoder sample deadline, the configured Encoder age limit, and 20 ms after staging.
The Behavior stops renewing velocity when the target or feedback is unavailable or outside the configured interval.

The [Motor and Encoder example](https://github.com/phoxal/examples/blob/main/getting-started/motor-encoder/README.md) shows complete System wiring and a Scenario.
