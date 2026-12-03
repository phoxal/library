# Matte optical reference panel

The fixture is an editable aluminum carrier, orange matte card and two rear mounting blocks.
The front matte plane is at the Component origin, with the panel facing +X.
A 180° turn around Z presents the card to a sensor looking along +X.
The collision proxy and the modeled card share the principal plane.
Its color is authored in the GLB rather than in the Solid's plain-color fallback.
The mass and inertia describe an illustrative lab fixture.

The [perception bench](https://github.com/phoxal/examples/blob/main/perception/range-sensing/README.md) fixes the plane 2 m from the sensor origin.
The [near-limit Scene](https://github.com/phoxal/examples/blob/main/perception/camera-inspection/README.md) reuses it at two distances.
Open the [Component](component.xml) or the [editable STEP](assets/optical-test-target.step).
