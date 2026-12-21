# Brio 101 bench results

The newer [dual-camera benchmark](FUEL-BENCH.md) uses a separate camera for FUEL and a different detector export.

On December 20, 2026 a Jetson Orin processed one 1280 × 720 MJPEG stream
from a real Brio 101 at 30 Hz. Each decoded frame went to CPU AprilTags
and GPU TensorRT FUEL detection in parallel. The camera faced an LCD
showing tag36h11 IDs 16 through 21 and a photograph of a yellow ball.
NetworkTables was off and the robot did not move.

## Six tags with camera-relative 3D enabled

| Metric | Earlier run | Updated run |
| --- | ---: | ---: |
| Frames after warmup | 720 | 900 |
| Expected IDs with a successful pose solve | 4,320 / 4,320 | 5,400 / 5,400 |
| Delivered tag frames per second | 29.93 | 29.93 |
| Median tag time | 24.41 ms | 18.13 ms |
| 95th percentile tag time | 34.11 ms | 24.66 ms |
| Frames above 33.33 ms | 42 (5.83%) | 7 (0.78%) |
| Maximum tag time | 43.49 ms | 38.85 ms |
| Reprojection error, median | 0.226 px | 0.320 px |
| Reprojection error, 95th percentile | 0.471 px | 0.688 px |
| Dropped frames during measurement | 0 | 0 |

Both runs already reached the camera rate. More frames now finish within
one capture interval. The updated run also returned a FUEL detection in
all 900 frames at 13.52 ms median and 19.23 ms at the 95th percentile.
A single static photograph tests concurrent load and repeatability.
It cannot measure detector accuracy across a season.

Timing starts when a decoded image is available and ends when the
pipeline finishes processing it. Queue time is included. Add sensor,
USB, decoding and transport time when measuring a robot control loop.
The two pipelines overlap, so summing the two times overstates latency.

The camera was calibrated with 36 checkerboard views. The fit was
0.335 px RMS. Five folds of withheld views with the board poses refitted
gave 0.355 px RMS. Reprojection error increased between live takes,
which used different images. On the same 90 saved frames, the CPU batch
solver and reference agreed on the 300 pose outputs at relative tolerance
1e-8 and absolute tolerance 1e-9. Low pixel error alone cannot establish distance accuracy or
disambiguate a nearly head-on tag. No measured camera mount or field
layout was assumed. No robot or field position was validated.

## Can the detector read small tags?

Two configurations processed identical Brio images of IDs 3 through 8 at
different sizes and rotations. Each frame had six expected IDs or none.
Both configurations required zero corrected bits and a decision margin
of at least 30. The second configuration retried rejected candidates and
allowed one bounded full-resolution search for a recently missed ID.
A recent detection can choose where to search. Only pixels from the
current frame can produce a result.

| Approximate width in the captured image | Standard decode | With recovery |
| --- | ---: | ---: |
| Larger than 56 px | 216 / 216 | 216 / 216 |
| About 56 px | 272 / 504 | 476 / 504 |
| About 46–53 px | 148 / 432 | 272 / 432 |
| Under 43 px | 8 / 216 | 34 / 216 |
| All sizes | 644 / 1,368 (47.1%) | 998 / 1,368 (73.0%) |

The replay retained every baseline ID and added 354 correct observations.
No unexpected or duplicate ID appeared, including on 36 empty frames.
The 95th percentile corner reprojection residual rose from 0.311 to
0.556 px over the enlarged set of solves. Small targets remain difficult.
These are repeated frames from a screen, so the observations are correlated.
Use the hit counts for comparison. They cannot predict the probability of
a successful field measurement. Leave ambiguity and latency checks enabled.

## Repeat the checks

1. Follow the [Jetson instructions](../deploy/jetson/README.md) and
   [calibrate the exact camera mode](../deploy/jetson/README.md#screen-calibration-and-tag-checks).
   The measured setup used 3.6 ms manual exposure, dynamic frame rate off,
   two V4L2 buffers, five optimized Pupil threads, quad decimation 2,
   recovery and batched pose enabled. Use lighting appropriate for the lens.
2. Open [the local tag board](../tools/tag-board.html) on the laptop.
   Use `0`, `1`, `3`, `6`, the group selector and rotation slider. Measure
   the displayed outer black edge for 3D. Its size changes with layout.
   The Swift viewer in the Jetson instructions can also display a FUEL
   photo. Stop the live camera reader before starting a separate profiler.
3. Run the 900-frame profile command with the expected IDs. Use the same
   resolution and exposure and keep the entire board in view. Review missing
   and extra IDs, valid poses, ambiguity, dropped frames and tail latency.
   For a recovery comparison, replay identical images with the setting
   off and on. Separate live takes also change blur and sensor noise.
4. Run `python -m scripts.benchmark_tags --cases 100 --height 720` and
   repeat with `--height 800`. These cases render moving, defocused,
   occluded and substituted tags along with texture and empty frames.
   Each run had 800 positive and 200 negative frames. No baseline detections
   were lost and no unexpected or stale IDs appeared in either run.
   The 800-line and monochrome checks used software fixtures. The physical
   camera test used a 720-line color Brio only.
5. With the pinned Pupil build available, run
   `python -m pytest -q tests/test_tag_recovery.py`. This exercises all
   587 codes at four rotations, flipped cells, blur, timeout, missing targets
   and crop coordinates. The stock ARM binding uses one thread per camera
   because repeated restarts exposed a worker crash. The optimized build
   has its own completion barrier. The sanitizer test in
   `scripts/test_pupil.sh` accepts the same pinned source archive.

## Before using poses on a robot

Restore and measure the physical black edge. The installed bench profile
defaults to 0.1651 m. Use a different value if your print measures
differently. Verify range and bearing against measured floor marks at
several distances, off-axis and during turns. Record accepted and rejected
poses with their capture times. Check consistency against odometry only
after setting the measured mount and the correct layout. Keep robot
motion off while commissioning vision.
