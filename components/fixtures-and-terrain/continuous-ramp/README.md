# 15° continuous pitch test ramp

This buildable test coupon uses two 600 mm runs at 15°, a 250 mm low section and a 180 mm width.
The CAD shows the continuous deck, recessed underside pockets and rubber feet.
It uses the 15° pitch in the [NIST continuous ramp test method](https://www.nist.gov/el/intelligent-systems-division-73500/test-methods) as a design reference.
This compact fixture has its own dimensions and does not represent the full NIST course.

The [Component](component.xml) uses a fixed triangle mesh, which preserves the low section that a convex hull would bridge.
In a Scene, place this single-Solid Component as Fixed.
Sealed deck contact coefficients and the mass and inertia are illustrative estimates.
Use separate calibration measurements for different finish, humidity or wheel materials.

The [terrain traverse](https://github.com/phoxal/examples/blob/main/motion-and-contact/terrain-traverse/README.md) rolls the Library bearing through the valley and up the far slope.
The [STEP](assets/continuous-ramp.step) and [GLB](assets/continuous-ramp.glb) were generated with CadQuery 2.6.1.
