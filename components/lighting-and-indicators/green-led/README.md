# Green LED Indicator

This nominal 6 mm indicator exposes a Solid-attached typed Light output.
Its parent System supplies power and a Computing Host.
The simulated indicator starts off and turns on when a caller holds `SetLight { on: true, effect_ms: 60 }` with `light.set.set_for(...)` on a `LightClient`.
An off command or command expiry turns it off.
The Driver reports hardware output as unavailable.
The [blue LED bench](https://github.com/phoxal/examples/blob/main/hardware-benches/esp32-led-bench/README.md) demonstrates the same power and Computing arrangement with a direct beam.

| Quality | Parameters |
| --- | --- |
| Derived | Cylinder mass from geometry and assumed plastic density of 1180 kg/m³ |
| Approximate | 0.06 W on-state load and nominal package geometry |
| Unsupported | Photometric output, electrical transients and hardware calibration |
