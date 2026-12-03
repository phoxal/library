# 5 mm Blue Breadboard LED

This Component models a diffused, through-hole blue indicator with bent leads.
Its Solid includes a rounded blue epoxy lens, cathode flat, unequal square leads, reflector cup, die and bond wire.
Connect the continuous `light.set` input to a Behavior or Controller.
The [GPIO LED bench](https://github.com/phoxal/examples/blob/main/hardware-benches/gpio-led-bench/README.md) shows the typed output Provider and its GPIO requirement.
The [ESP32 optical bench](https://github.com/phoxal/examples/blob/main/hardware-benches/esp32-led-bench/README.md) uses the same Component to verify the simulated beam and shadows.

| Quality | Parameters |
| --- | --- |
| Sourced | 5 mm package, 465 nm dominant wavelength, typical 0.9 cd on axis at 20 mA and 60° full viewing angle at half intensity |
| Derived | 30° half-intensity angle, nominal 66 mW load at 20 mA and 3.3 V, inverse-square direct illuminance and geometric occlusion |
| Approximate | Smooth angular falloff, visible die emission, sRGB color, finite light range, epoxy appearance, formed lead dimensions and estimated mass |
| Unsupported | Lens refraction and volumetric scattering, temperature, individual part variation, current-dependent LED behavior and hardware calibration |

The optical reference is the Kingbright WP7083QBD/G. [Manufacturer datasheet](https://www.kingbrightusa.com/images/catalog/SPEC/WP7083QBD-G.pdf)

The [editable STEP](assets/blue-led.step) and [GLB](assets/blue-led.glb) were generated with CadQuery 2.6.1.
The light originates at the modeled die surface inside the epoxy lens.
