# RealSense D435

One aluminum enclosure carries the depth and RGB streams, each with its own optical origin, field of view and intrinsics.
The original CAD models the 90 × 25 × 25 mm exterior, black optical fascia, separate lens windows and mounting and USB features.
The authored mass is 72 g.
Optical offsets follow the published nominal model, including the 50 mm stereo baseline and depth origin 4.3 mm behind the front plane.
The enclosure inertia and details beyond the dimensioned references are estimates.
[Product specifications](https://www.realsenseai.com/products/stereo-depth-camera-d435/) · [D400 datasheet](https://www.intelrealsense.com/wp-content/uploads/2020/05/Intel-RealSense-D400-Series-Datasheet-May-2020.pdf) · [Nominal RealSense transforms](https://github.com/realsenseai/realsense-ros/blob/960306819f45006ca3f903aa046bed32c509679a/realsense2_description/urdf/_d435.urdf.xacro)

| Stream | Simulation |
| --- | --- |
| Depth | 87° × 58°, 31 × 17 output, 0.28 m minimum Z, 1 mm output units |
| RGB | 69° × 42°, 29 × 17 output, 0.1 m near limit |
| Cadence | 34 ms per frame, approximately a 30 fps stream at a 2 ms physics step |
| Power | 3.25 W shared nominal reservation represented as 2.85 W depth and 0.40 W RGB |

Depth uses optical-axis distance and quantizes in disparity space at 1/32 of a native pixel before encoding millimeters.
Its effective native focal length comes from the chosen 848-pixel mode and the nominal 87° horizontal field of view.
Image downsampling therefore does not magnify the depth quantization error.
RGB and depth both find the visible CAD surface, including surfaces behind alpha-masked openings.
RGB adds GLB colors, textures, emissive materials and diffuse lighting from up to four captured powered emitters.
The model approximates stereo output with geometric depth and a disparity grid.
It omits actual correspondence, IR dot projection, rolling-shutter distortion, automatic exposure, lens distortion, specular response and per-unit calibration.
[RealSense disparity characterization](https://dev.realsenseai.com/docs/white-paper-subpixel-linearity-improvement-for-intel-realsense-depth-cameras/)

The [perception bench](https://github.com/phoxal/examples/blob/main/perception/range-sensing/README.md) checks a reference distance.
The [near-limit example](https://github.com/phoxal/examples/blob/main/perception/camera-inspection/README.md) shows how an object can be visible in RGB while depth at the same part of the image has no return.
Both use the same [Component](component.xml) and [STEP geometry](assets/realsense-d435.step).
