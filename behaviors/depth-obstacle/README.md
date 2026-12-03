# Depth obstacle

Connect a [Depth Camera](https://github.com/phoxal/phoxal/blob/main/src/capabilities/camera.rs) to `depth.frame` and read the result from `obstacle`.
Set `near_distance` in metres, `minimum_valid_samples` from 1 to 225, and `maximum_sample_age_ns` from the expected capture and delivery timing.
Use a maximum age within the camera's own freshness window.

The Behavior checks the latest available frame at 50 Hz.
It scans every pixel in the middle half of each image axis and ignores zero depth values.
A measured point at or below the threshold reports `Near`, including a thin return between the coverage grid points.
To report `Clear`, the nearest return must be beyond the threshold and the grid of up to 15 × 15 pixels must contain at least `minimum_valid_samples` valid readings.
Missing, stale, or insufficiently covered frames give `Unavailable` when there is no measured near return.
An estimate keeps the frame's capture time and expires at the earliest of the frame deadline, the configured capture age limit, and 40 ms after classification.

The reported distance is quantized to the camera's millimetre samples.
The reported state applies to the monitored central region.
