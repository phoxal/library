# Vacuum Tool Fixture

The modeled cup mouth is 22.5 mm along the tool body's local +Z axis, opposite its flange.
The containing System's Host and simulation supply serve the tool.
Refresh `SetVacuum { engaged: true }` on `vacuum.set` as a continuous Command and observe `vacuum.grip` for grip status.
Use `set_for` with `SetVacuum { engaged: false }` to release the cup.
The simulated cup also releases on command expiry or loss of power.
The built-in provider uses a 25 mm contact radius, 30 N holding limit, 20 ms engagement delay and 4 W modeled power draw.

| Quality | Parameters |
| --- | --- |
| Derived | Mass from nominal cylinder geometry and assumed density |
| Approximate | 50 mm cup, rigid contact and holding, engagement delay and power draw |
| Unsupported | Cup compliance, seal leakage, pressure, airflow and physical hardware actuation |

The [load bench](../../../systems/fixtures-and-terrain/vacuum-load-bench/README.md) checks model failure above the holding limit and recovery after the engagement command expires.
The geometry and model parameters are illustrative.
The hardware Driver reports `Unavailable`, and physical calibration remains open.
