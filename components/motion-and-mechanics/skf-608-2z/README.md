# SKF 608-2Z/C3 bearing

The CAD uses the published 8 mm bore, 22 mm outside diameter, 7 mm width and 12.1 g assembly mass.
The [STEP](assets/skf-608-2z.step) has separate races, two steel shields and illustrative internal balls.
The [GLB](assets/skf-608-2z.glb) retains the outer details and open bore.
Its collision hull supports rolling on the outside race.
It does not simulate insertion through the bore or motion between the races.
[SKF dimensional and mass reference](https://www.skf.com/rs/products/rolling-bearings/ball-bearings/deep-groove-ball-bearings/productid-608-2Z%2FC3)

The [Component](component.xml) models the bearing with estimated inertia.
Its friction and rolling resistance are illustrative values for dry contact between the assembly and the test deck, separate from bearing torque under an installed shaft load.
The [terrain traverse](https://github.com/phoxal/examples/blob/main/motion-and-contact/terrain-traverse/README.md) uses it as a passive roller.
The STEP and GLB were generated with CadQuery 2.6.1.
