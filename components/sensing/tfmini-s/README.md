# Benewake TFmini-S

The assembly uses a 42 × 15 × 16 mm enclosure and 5 g nominal mass.
The STEP models the rounded PC/ABS body, recessed twin optics and rear connector.
The sensing origin sits on the receiving optical axis and points along Component +X.
The sensor draws power from the enclosing System's simulation supply.

| From hardware | Captured model |
| --- | --- |
| 0.1–12 m for a bright reference target | Axial cast over the same nominal interval |
| 1 cm output resolution, ±6 cm through 6 m, ±1% farther out | Centimeter bins and a seeded symmetric error envelope using the larger absolute or relative bound |
| 100 Hz default rate, up to 0.7 W at 5 V | 10 ms sample period and 0.7 W reservation |
| UART serialization and internal processing | Illustrative 2 ms delivery delay at the bench's 2 ms physics step |

Accuracy specifications set an error bound.
The uniform noise distribution, inertia and optical center within the enclosure are modeled estimates.
The single-ray model omits the approximately 2° footprint, reflectivity-dependent dropouts, ambient immunity and packet behavior.
The measured hardware values here come from the [Benewake datasheet](https://en.benewake.com/uploadfiles/2024/04/20240426140025367.pdf).

The two occurrences in the [perception bench](https://github.com/phoxal/examples/blob/main/perception/range-sensing/README.md) use the same [Component](component.xml) and [editable CAD](assets/tfmini-s.step).
