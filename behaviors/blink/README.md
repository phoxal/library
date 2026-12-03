# Blink

Blink alternates a typed `light.set` Command on and off once per logical second.
It renews the continuous request every 10 ms with a 60 ms validity, so the receiving Driver can turn the light off when renewal stops.
The same Behavior drives the simulated Light and a GPIO-backed Light Provider.

The [GPIO LED bench](https://github.com/phoxal/examples/blob/main/hardware-benches/gpio-led-bench/README.md) shows the connection and physical GPIO requirement.
The [ESP32 optical bench](https://github.com/phoxal/examples/blob/main/hardware-benches/esp32-led-bench/README.md) uses the same Behavior to check the modeled beam and shadow.
