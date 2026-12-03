# Yellow TT 1:48 Dual-Shaft Gearmotor

This is the straight yellow plastic 3–6 V TT motor with the dual output shaft and nominal 200 RPM class.
Attach the motor to its support at the `housing` Solid and attach the load to the `shaft` Solid.
Both output ends belong to the same rotating Solid and share one internal revolute Joint.
The parent supplies power and a Computing Host.
The typed Driver exposes a continuous `effort` port for shaft torque requests.

| Fidelity | Model |
| --- | --- |
| Sourced | Straight yellow gearbox, steel motor can, 36.6 mm through-output span, 1:48 nominal ratio, 30.6 g assembly mass and 3–6 V range |
| Derived | At the 6 V bench setting, the nominal 200 RPM maps to 20.94 rad/s, the listed 0.8 kgf·cm stall torque maps to 0.07845 N·m, and 160 mA no-load and 1.5 A stall map to 0.96 W and 9 W |
| Approximate | Original external CAD, mass split, reflected armature inertia at the output, convex collision geometry and torque and speed envelope |
| Unsupported | A built-in encoder or brake, gearbox backlash, load-dependent motor curves, wiring and thermal behavior |

The [Adafruit technical drawing](https://cdn-shop.adafruit.com/product-files/3777/3777_diagram.jpg) sets the main mating dimensions.
The shaft inertia includes an estimate of the motor armature reflected through the 48:1 reduction.
Their [TT 1:48 product reference](https://www.adafruit.com/product/3777) reports sample no-load speeds up to 250 RPM at 6 V and lists 200 RPM as the nominal class used by this example.
The assembled STEP and separate housing and shaft GLBs were generated with CadQuery 2.6.1.
