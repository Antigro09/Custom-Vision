# 1086 • Two cameras on one Jetson

**Bench measurement, December 20, 2026 (local time).** One Jetson Orin Nano Super (L4T R36.4.7) processed two independent 1280 × 720 MJPEG streams while the live dashboard was open. Twenty synthetic scenes appeared on a laptop display beside three tag36h11 markers. NetworkTables and robot motion stayed off. This does not establish competition accuracy, stereo range or absolute field pose.

| 147-second run | Brio 101 · 3D tags | C310 · FUEL |
|---|---:|---:|
| Processed frames, including changes of scene | 4,398 | 4,380 |
| Mean frames/s | 29.91 | 29.79 |
| Slowest observed 10 s window, frames/s | 29.7 | 29.6 |
| Median host processing | 18.71 ms | 12.83 ms |
| 95th percentile | 31.75 ms | 25.16 ms |
| 99th percentile | 43.20 ms | 34.24 ms |
| Frames over 33.33 ms in scored windows | 141 of 3,461 | 38 of 3,445 |
| Reader skips during run | 2 | 0 |

Host time starts after USB delivery and decoding and ends before preview and publication. It includes scheduling delay. It cannot measure exposure-to-roboRIO latency. The C310 JPEG decode took another 5.67 ms median. GPU work for the first pass, including copies and synchronization, took 9.01 ms median. The median total host time was 11.22 ms on 2,480 one-pass frames and 19.55 ms on 965 frames with a second look. The application skipped no frame IDs in the recorded run. Reader skips above refer to newer camera data overwriting unread images. No C310 JPEG was rejected in this interval.

The first 147 one-second tegrastats samples averaged 8.31 W at VDD_IN with a 49.13 °C peak junction temperature. Median process RSS was 609 MiB, excluding memory charged elsewhere. Mean process CPU usage was about 1.78 cores. These are bench observations. Size the electrical supply for peak loads and converter losses separately.

## What the cameras saw

Count scores use the settled portion of each scene, from 1.45 s after requesting the image to 80 ms before the CSV snapshot. Camera FPS uses the whole run. The same scene appears in many successive frames, so these are stability tests on 20 layouts.

- **AprilTags** had exactly three valid camera-relative poses on all 3,461 scored frames. All 942 separate status samples reported IDs 16, 17 and 18. Tag size on screen was not surveyed. See [calibration, six-tag test and 10-minute run](BRIO-BENCH.md) for separate Brio measurements.
- **FUEL** matched expected total members, returned boxes and number of piles on 3,236 of 3,445 scored frames (93.93%). Full sorted group sizes matched on 882 of 942 separate status samples. These measures do not test box overlap.
- **22 balls** appeared as two piles of 12 and 6 plus four singles. All 172 scored frames matched the totals. **100 balls** appeared as one box on 172 of 172. All eight spread balls stayed separate on 171 of 171. No user-defined ball count cutoff was applied. Input resolution, network output capacity and transport sizes are finite.
- All 209 count failures came from three layouts. Two separate distant piles matched 169/172, a 24-ball pile with 27-pixel source diameters matched 111/173 and the 21-pixel case matched 30/174. Those sizes are in the chart before display and recapture. In the smallest case the detector saw zero on 68 frames and sometimes overcounted. Do not interpret a missed detection as an empty corridor.

## Changes measured separately

| Experiment | Before | After | Comparison |
|---|---:|---:|---|
| Median isolated detector time | 4.16 ms | 3.65 ms | 512 × 512 to 512 × 320, 980 calls each |
| Median distant-pile detector time during live load | 14.19 ms | 10.11 ms | CPU to CUDA tile preparation, 504 calls each |
| Median 100-ball preview drawing | 12.13 ms | 0.86 ms | Full-size annotations then shrink vs. shrink first and draw one pile |
| 100-ball Java frame payload | 4,317 B | 163 B | Individual records vs. one pile, excludes NT overhead |
| Mixed 22-ball Java payload | 1,037 B | 377 B | Six boxes after grouping |
| Eight singles | 449 B | 449 B | No grouping |

The detector comparison alternated full raw heads with the same weights in square, rectangle, rectangle, square order. Each block used 14 synthetic scenes and 35 repeats. The rectangle removes 192 padding rows on 720p and preserves 512 × 288 image content. Both shapes matched 400/403 synthetic boxes at 0.50 IoU with two extra boxes. All three misses and both extras came from the distant scene. The raw head sends all qualifying predictions to suppression instead of exporting a fixed top-K list. Each of the 100 close balls still contributes evidence. Grouping saves object allocation, drawing and transmission work after inference. It cannot make the first neural pass cheaper.

The optional recheck packs suitable small regions into a single second inference. Candidate scores below 0.50 only guide where to look. The second pass still requires the normal detector threshold and a confident pile. Paired CPU and CUDA preparation produced identical decoded results on 64 captured images repeated 18 times. Empty or ordinary images do not require another network call. Metric and stereo paths retain individual geometry. See the [FUEL guide](FUEL.md) and [Jetson settings](../deploy/jetson/README.md).

## Where it fails

- On nine [Project516 validation photos](https://huggingface.co/datasets/project516/rebuilt-fuel-dataset), both raw exports matched 22/23 labeled balls with no extras. A small photo set cannot represent match conditions.
- The optional yellow shape check reduced false members from 150 to 23 on 80 synthetic negative images (seed 1086). All 23 remaining false members were printed digits on 10 of 20 number patterns. The same thresholds can also reject balls under unusual lighting. All 32 simpler negatives stayed clear.
- Both ungrouped CPU exports matched only **1/540** labeled balls in 225 positive broadcast frames from [Team Paradox, parallax-det-v5](https://huggingface.co/datasets/TeamParadox/parallax-det-v5), validation prefixes `hz_` and `ch_corner_`. Median short side at model scale was 5.89 pixels. Some visible balls lack labels, so no precision estimate is inferred. The optional recheck and shape test were off in this separate stress test.
- Test next with a moving robot, actual game pieces, yellow numbers and tape, changing exposure, occlusions and long sight lines. Split evaluation by recording session. Measure timestamp age and robot-relative range independently before control.

## Reproduce

Use the [Jetson setup](../deploy/jetson/README.md) for build steps. The installed dual profile used manual Brio 24 ticks, C310 55 ticks and gain 112, dynamic frame rate off, calibrated 3D tags with five optimized Pupil workers, native C310 MJPEG, CUDA preprocessing, raw FP16 TensorRT FUEL with `group_fuel`, `refine_small_fuel` and `check_fuel_shape` enabled. Use local settings for your cameras. The score threshold was 0.50 and NMS IoU 0.45. The tested 512 × 320 ONNX SHA-256 was `c5ca7c7b2d27fcc690913e3e1f2e5b6cbbfec22cda6efa0084ac2d0a455c6d35`.

```bash
# Inside the private Jetson package
model=models/fuel-512/best.onnx
engine=models/fuel-512/best.engine
"$JETSON_PYTHON" scripts/benchmark_clusters.py --model "$model" --engine "$engine" --repeat 35 --report /tmp/individual.json
"$JETSON_PYTHON" scripts/benchmark_fuel_groups.py --model "$model" --engine "$engine" --repeat 50 --preview-width 640 --report /tmp/groups.json
"$JETSON_PYTHON" scripts/benchmark_fuel_checks.py --model "$model" --engine "$engine" --seed 1086 --report /tmp/negative.json

# In the desktop source checkout
.venv/bin/python scripts/benchmark_clusters.py --extended --export build/scenes
.venv/bin/python scripts/benchmark_broadcast.py --model models/fuel-512-full/best.onnx --archive /path/to/val.zip --report build/domain-shift.json
```

The tested archive SHA-256 was `1e01377923c191f61acc1663dc135c68153d3fad3afaccc4b4685e05a4508caf`. Obtain it from the source. Images and trained weights stay outside Git.

Show one chart at a time with tags fixed beside it. The camera test used the following order, about 7.25 s each. `medium` is an extra replay-only fixture.

```text
mixed hundred spread single wide near sixteen pack thirtysix sixtyfour
overlap motion far combo twopiles midfar small decoy micro empty
```

Save `/api/performance.csv` at every change since the dashboard only retains ten seconds. Deduplicate overlapping windows by pipeline and frame ID, and start a new series on restart. Compare the settled frame counts to the chart truth and separately check reported IDs and group sizes with `/api/status`. Recheck on a different screen or physical setup before drawing range conclusions.
