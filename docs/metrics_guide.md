# Calibration Metrics

The node reports three errors, in pixels. Only the last two describe the quality of the calibration.

| Metric | What it is | Use |
| :--- | :--- | :--- |
| `rmse_with_offsets_px` | residual after moving the board of every frame by its own offset | quality of the corners, **not** of the extrinsics |
| `rmse_px` | reprojection error with one transform for all the frames | fit of the extrinsics |
| `rmse_leave_one_out_px` | error on each frame when it is not used in the solution | what to expect on new data |

The LiDAR cannot see the printed corners: the position of the board along its own plane is uncertain by a few
centimetres, and the optimisation gives every frame an offset to absorb it. These offsets also absorb errors of the
extrinsics. Example, snapshots of 2 May 2026: 1.35 px with offsets, 8.8 px without, 9.4 px leave-one-out. The value
of about 1.4 px in the thesis is the first one.

## Interpretation

With $`f \approx 1000`$ px, 1 px is 1 cm at 10 m, and an error of 1 degree is 17 px at every distance.

* A cone at 10 m is about 20 px wide: below about 5 px of leave-one-out error most of its points fall on the mask.
* A leave-one-out error much larger than the RMSE means too few or too similar frames.

## Uncertainty

The file also contains the standard deviation of every parameter, and the node warns when:

* the distances of the board cover less than a factor of 2;
* the board is always at a similar height: pitch and vertical translation cannot be separated;
* pitch or vertical translation are uncertain.

A low error with these warnings is not a good calibration: it fits the boards at 2-3 m and can be wrong by tens of pixels
at 10 m.

## Check on cones

Run the fusion on a bag recorded with the same mounting and look at `/fusion/debug_projection`: the LiDAR points must
follow the cones at every distance. `Fused / LiDAR cones in view`, printed when the fusion stops, compares two
calibrations on the same bag.
