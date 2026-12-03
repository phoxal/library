# Waveshare DDSM115

The stationary hub and rotating outer shell, wheel and tire are separate Solids joined by one revolute axle.
Attach the `stator` Solid to a bracket or chassis to hold the stationary end.
The parent supplies the 18 V nominal bench power and a Computing Host.
Both Providers use the standard `motor.velocity` command for signed speed within the model's ±200 RPM limit.
Waveshare specifies signed speed-loop commands in the [DDSM115 communication protocol](https://www.waveshare.com/wiki/DDSM115#Communication_Protocol).
The Driver bounds the admitted velocity request by the command and Encoder deadlines.
The `encoder.state` port publishes the fresh single-turn angle in `[0, 2π)` with signed velocity and the original sample time.
Simulation uses the modeled 4096 counts per turn.
The estimated simulation velocity gain keeps the modeled rover within its stop tolerance during a loaded transfer.
The physical Provider follows the motor's firmware response.
The hardware Provider uses the documented 8-bit single-turn angle and signed RPM from the same DDSM115 status reply.
The Development Host supplies an addressed RS485 grant with a local RPM limit and a measured reply budget.
The Provider requires a budget that fits the original 30 ms encoder lifetime and the Host's reserved braking slots.
The Host schedules a brake when physical velocity authority expires.
A brake reply acknowledges the request; it does not measure stationary wheel speed.
The Robot V1 artifact exercised both wheel Drivers on an emulated ARM64 Host.
The actual USB adapter, motors and physical stopping behavior still need controlled bench qualification.

| Fidelity | Model |
| --- | --- |
| Sourced | Ø100.7 × 43 mm tire, 65.5 mm mounting-face-to-cover envelope, 765 ± 15 g assembly mass, 18 V nominal supply, 200 ± 10 RPM no-load speed, 115 RPM at 0.96 N·m, 2 N·m locked-rotor torque and 4096 encoder counts per turn |
| Derived | 0.001534 rad encoder spacing, 20.94 rad/s nominal no-load speed, 12.04 rad/s rated speed, 4.5 W electronics/no-load allowance and 48.6 W peak electrical cap from the 0.25 A and 2.7 A current ceilings at 18 V |
| Approximate | External CAD, rigid contact envelopes, friction, 245 g stationary and 520 g rotating mass split, 0.00087 kg·m² axial rotor inertia, sample cadence and winding-loss estimate |
| Unsupported | RS485 frame transport, current and speed loop dynamics, the firmware brake command, thermal limits, rubber deformation and field calibration |

The modeled peak is the locked-rotor point.
The torque envelope interpolates through that point, the rated point and the no-load speed.
At 18 V, the winding-loss estimate rises with the square of applied torque and reaches 44.1 W above the no-load allowance at 2 N·m.
This gives about 26.2 W total at 115 RPM and 0.96 N·m, excluding the separate encoder and Computing reservations.
Waveshare lists 1.5 A rated in its Wiki and 1.25 ± 0.05 A on the product page.
The model uses the published endpoints, and the rated power is an estimate pending a measured torque, speed and DC supply trace.
Continuous duty at peak torque and thermal protection are outside this model.

The wheel's three rubber cylinders and two alloy cylinders are simplified tread, shoulder and cover envelopes on one rigid rotor.
The tread approximates the outer running strip; the rendered CAD retains the grooves and internal profile.
Stator contact uses an estimated steel-dominant housing.
Fasteners, windings, grommet and electronics contribute through the manual mass and inertia.
Changing a material density leaves those authored mass properties in place.
The axial inertia is below the 0.00132 kg·m² upper bound obtained by placing the entire rotor mass at the outer tread radius.
Measuring the stationary/rotating mass split and axial inertia would establish tighter bounds.

Use circular differences for successive encoder samples when the travel between them is known to be less than half a turn.
An accumulated odometer needs an explicit initial reference and a policy for missed samples.
The rotating assembly has a light index mark for visual testing.
The assembled STEP and separate GLBs were generated with CadQuery 2.6.1.
The [Waveshare Wiki](https://www.waveshare.com/wiki/DDSM115), [product specification](https://www.waveshare.com/DDSM115.htm) and [reference STEP](https://files.waveshare.com/upload/c/c9/DDSM115_STEP.zip) are the dimensional and hardware references.
