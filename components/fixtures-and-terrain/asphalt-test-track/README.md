# Asphalt dry–wet test track

This 1.6 m × 0.62 m road section has a 2% crown, a chamfered base and two finishes meeting at 0.8 m.
Both finishes belong to one continuous fixed triangle mesh.
Studio binds the named CAD surfaces to **Asphalt - dry** and **Asphalt - wet**.
The contact inspector reports the region where the solver applied friction and restitution.

The coefficients represent illustrative friction for a dry and a wet test surface.
They are inputs for controlled comparisons and do not model water film, drainage, hydroplaning or a measured tire.
The nominal mass and inertia are estimates based on the assembly dimensions and do not affect a fixed track.

Open the [dry–wet terrain Scene](https://github.com/phoxal/examples/blob/main/motion-and-contact/terrain-traverse/asphalt.scene.xml) to inspect the track under the same SKF bearing used in the continuous pitch example.
The [STEP](assets/asphalt-test-track.step) and [GLB](assets/asphalt-test-track.glb) were generated with CadQuery 2.6.1.
