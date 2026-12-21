# Train FUEL tracking for a real kitbot

[Separate robot detection, ball speed and recording plan](MOTION.md)

Start with the [Jetson bring-up](../deploy/jetson/README.md). Open one camera process at a time with the robot disabled. The [Orange Pi appliance](../deploy/orangepi/README.md) handles the AprilTags. Use the team's existing NVIDIA environment. Never replace CUDA, PyTorch or TensorRT with desktop packages on that machine.

| Stage | Input | Output to inspect |
|---|---|---|
| Pixel tracking | Two synchronized views, detector on the left eye | Pixel boxes, class, confidence and track ID. Keep NetworkTables off initially. |
| Stereo | Rectified left center and right correspondence, measured baseline, intrinsics | Depth, robot-relative position and uncertainty. Reject an ambiguous match. |
| Corridor | Independent lower-resolution dense stereo and mount | Unknown, clear or blocked. A possible obstruction takes priority over an attractive target. |
| Local planning | Fresh metric frame, capture-time pose history and surveyed boundaries | A feasible timed approach, a hold or a rejection. No shooter or intake in this build. |

The [Java guide](../../Custom-Vision-Java/docs/SEASON.md) covers `getClosestFieldObject("fuel", estimator::sampleAt)` and the [tag-free motion experiment](../deploy/jetson/README.md#java-and-experimental-tag-free-tracking). A measured start and capture-time robot pose are enough to place a ball on a local map. Wheel slip and visual odometry error accumulate between known references. Keep the depth clearance check separate from target detection.

## How a pile appears on the dashboard

Enable **Group nearby FUEL balls** in the object settings or set `settings.group_fuel: true`.
A group has one enclosing box and a `ball_count` for the visible detections.
The grouping radius is 0.65 times the larger box dimension. A pair connects
if their radii overlap and the size ratio is at most 1.8. Connections can
form a chain. A lone ball keeps its original box. The group confidence is
the highest member score. Touching rows can join, and hidden balls cannot
be counted reliably. Keep individual labels when training this model.

For ordinary pixel-only detection the Jetson combines the numeric boxes before
Python object construction, geometry, drawing and transport. The model sees
the full frame once, independent of ball count. **Recheck distant piles**
(`refine_small_fuel`) can run one additional pass containing several magnified
regions when small candidates are ambiguous. The normal score threshold still
applies. **Check yellow fill and shape** (`check_fuel_shape`) can reject
non-round or poorly filled detections before grouping. Both switches need a
grouped, single-class raw FUEL export. Validate the shape check under local
lighting. See the [two-camera results](FUEL-BENCH.md) for timings and known
misses.

A calibrated range, stereo
or segmentation pipeline keeps individual detections for correspondence and
only combines the preview. Never infer range from the width of a pile.
Disable grouping to inspect the underlying boxes. For a direct cluster model,
collect separate group labels, test precision on loose balls, and measure
the result against this baseline before changing the network.

## 1. Identify the camera before designing around it

The [MMlove listing B0D8T3ZSL4](https://www.amazon.com/dp/B0D8T3ZSL4) is an identifier. USB packing, resolution, timing, color, rectification and field of view remain unconfirmed. On the Jetson, run `python -m custom_vision.stereo_setup inspect`. Cover each lens separately and move an object across both views. Check the actual simultaneous exposure and left/right order. Two Linux nodes can also be different functions of one device.

* Two synchronized feeds use `dual_v4l2`, **one eye's** width, `right_source` and a common monotonic clock. The starting skew ceiling is 2 ms. A close USB arrival time alone cannot establish hardware synchronization.
* One wide feed uses `sbs_left_first`, **combined** width and no right source. Use `rectified_dual_v4l2` or `rectified_sbs_left_first` only after checking that the device already performs rectification at this resolution. Never correct an already rectified image twice.
* Start with a copy of [jetson-track-trt.yaml](../config/jetson-track-trt.yaml) and its on-device engine. [jetson-track.yaml](../config/jetson-track.yaml) is a separate color baseline. If the camera delivers grayscale, yellow matching is unavailable. Test the learned detector and a textured correspondence method independently. Unsupported or ambiguous matches must stay untrusted.

### Place the arch using the measured blind zone

Use a stiff, centered, adjustable bracket and leave room for a 10–25° downward tilt. Measure from the robot origin to the **rectified left eye**, including the offset of the left eye from the middle of the camera. Check cable strain and flex. Tape a real ball at the intended stop and at each edge of the steering corridor.

A centered pinhole estimate for the nearest visible center is `x_mount + (height − radius) / tan(pitch_down + vertical_FOV / 2)`. With an illustrative 0.80 m height, 0.075 m radius, 45° vertical view, zero forward offset and 10° downward pitch the center disappears inside about 1.14 m. A 0.91 m target stop would already be blind. About 16° just reaches the center, with no margin. Keep the **whole** ball visible in both eyes and independently verify the floor corridor. Increase the tilt, lower the camera or stop farther out. The [interactive mounting sketch](../../FRC-1086-Rebuilt/docs/1086-Autonomy.html#mount) lets you substitute measurements.

### Calibrate and independently check it

These are **example** MJPG modes and checkerboard dimensions. Enter advertised modes, inner corner counts and measured square pitch in metres. Capture 30–50 distinct, sharp board views including tilted corners, near and far. For a packed camera omit `--right` and enter the combined width.

```bash
python -m custom_vision.stereo_setup capture --left /dev/video0 --right /dev/video2 \
  --width 800 --height 600 --fps 60 --skew-ms 2 --count 32 --output data/pairs01
python -m custom_vision.stereo_setup calibrate --input data/pairs01 \
  --cols 9 --rows 6 --square-m .025 --output calibration/pair01.json
```

Every fifth accepted pair is held back. The calibration screen requires p95 vertical mismatch ≤1 px and p95 span error ≤5%. Check actual balls against tape at varied ranges, angles and lighting, both still and moving. Measure disparity noise, range error floor, size and timing. A board fit alone does not qualify a live pose.

Copy [jetson-stereo.yaml](../config/jetson-stereo.yaml) to a fresh local config. Supply the calibration file relative to that config, baseline, noise, actual ball diameter and center height, measured camera transform (`translation_m` and `rotation_rpy_deg`) and validated detector settings. For rectified centers, `Z = fx × baseline / (u_left − u_right)`. The optical point [right, down, forward] becomes [forward, −right, −down] in robot conventions. Rotate with the measured roll, pitch and yaw, then add the left-eye translation. Transform into the taped frame using robot pose **at exposure**. The kitbot chooses its own stop distance in the robot configuration.

Compare CPU SGBM and [NVIDIA VPI CUDA stereo](https://docs.nvidia.com/vpi/3.2/python/build/vpi.stereodisp.html) on identical footage. Guard unknowns, false stops, missed props and temperature matter alongside p95 and p99 latency. Use the independent dense guard for large new objects. A classifier can identify a robot later if that helps strategy. Waiting for semantic identification would delay the stop. Low texture, reflections and blind spots can hide obstacles. Use fixed mapped barriers and soft unmanned crossing props in a closed supervised lane.

Measure the exposure-to-read correction and uncertainty. Verify timing only after measuring it, then run `python -m custom_vision.practice config/local.yaml`. The helper requires a verified bound ≤10 ms plus a usable pipeline binding. Keep the robot passive for first NT checks. Recheck a changed lens, mount, engine or calibration. Continue with [commissioning](../../FRC-Swerve-Kitbot/docs/COMMISSIONING.md).

## 2. Record and label real FUEL

Start with **300–500 varied pairs** to find the failure modes. A useful first target is about 2,300 curated pairs. These are starting budgets. Let errors on new days guide the next collection.

| Situation | Goal | What to change |
|---|---:|---|
| Singles and spread | 500 | Near edge, 1–4 m where visible, sides, shadows, carpet and floor |
| Touching and overlapping clusters | 600 | Groups of 2–12, partial balls, occlusion, several distances |
| Near singles versus a distant cluster | 400 | Swap sides, equal distances, obstacle detours, near ties |
| Turning and crossing props | 400 | Blur, motion, briefly lost targets, sudden depth changes |
| Empty and hard negatives | 400 | Yellow tape, clothing, reflections, floor markings, other round objects |

Keep all takes from a related day and site in one group and one split. Aim for about 70% train, 15% validation and 15% final test by **group**, with several distinct days and a new environment in the last split. Vary arrangements during a take. Never split neighboring frames randomly. Curate for diversity. A near-identical burst adds little. Change the session name each time. Use the exact geometry and format intended for deployment once calibrated.

```bash
python -m custom_vision.fuel_data capture --config config/local.yaml \
  --session d01-spread-01 --group d01 --split train --scenario spread --count 30 --interval .5
```

Transfer the entire `data/sessions/d01-spread-01` directory to the laptop. Keep `session.json`, `frames.jsonl`, `left`, `right`, `labels` and any `raw-left` and `raw-right` together. The camera index includes timestamps, skew when available and per-eye checksums.

1. Open [FUEL Review](../tools/fuel-review.html) locally in Chrome. Keep the neighboring JS and CSS files. Select one session directory. The tool reads local files with no network access.
2. Draw a tight box per identifiable visible ball in the **left** image. Allow overlapping boxes. Clip to the image and use visible extents consistently. Avoid inventing hidden centers. Use the loupe, right-click to remove a box, or undo. An unresolved frame needs review. Skip it until resolved.
3. Accept boxes or explicitly confirm a true empty frame. Export the JSON. Import a partial patch at any point, then reopen the folder to continue. A missing review blocks dataset creation. Exporting never writes to the source directory.
4. From the laptop's Custom-Vision directory run the following commands. Use the actual downloaded filename. Existing changes require `--replace` which backs up the old labels. A stale image, changed index or newer conflicting edit requires reopening the original session.

```bash
.venv/bin/python -m tools.fuel_review ~/Downloads/d01-spread-01.review.json --dry-run
.venv/bin/python -m tools.fuel_review ~/Downloads/d01-spread-01.review.json
# After labeling independent training and validation groups
.venv/bin/python -m custom_vision.fuel_data prepare --root data/sessions --output data/team-v1
```

The label `labels/000000.txt` for `left/000000.jpg` uses one line per ball, `0 center_x center_y width height` normalized to image dimensions. Two balls can look like this.

```text
0 0.342500 0.511667 0.140000 0.186667
0 0.450000 0.501667 0.132500 0.176667
```

Only a reviewed negative gets an empty file. The right eye is used for stereo checks. Log tape truth for a subset, including center forward/left, known obstacles, timestamp and guard state. Assess range, center error, missed stops and false clears independently of detector IoU. The [world-model guide](../../FRC-World-Model/docs/KITBOT.md) covers drive logs and physical approach results separately.

## 3. Train and measure

The pinned [Project516 dataset](https://huggingface.co/datasets/project516/rebuilt-fuel-dataset) has 53 usable photos and 111 boxes after excluding an orphan label. The [YOLO26n initialization](https://huggingface.co/Ultralytics/YOLO26) and data both list AGPL-3.0. Keep provenance, review the licenses before distribution and keep private captures and binaries outside Git. The downloader records revisions and verifies the downloaded content.

These are reproduction commands for a **fresh** training directory in the laptop export environment. The trained export already exists here. Use unique run and output names for new experiments.

```bash
export PYTORCH_ENABLE_MPS_FALLBACK=1 YOLO_OFFLINE=1 MPLBACKEND=Agg
PY=.venv-export/bin/python
"$PY" scripts/fetch_public_fuel.py
"$PY" scripts/prepare_public_fuel.py
"$PY" scripts/train_yolo.py --data data/public-fuel/fuel.yaml --weights models/yolo26n.pt \
  --name fuel-public-v1 --device mps --epochs 45 --batch 8 --imgsz 640
"$PY" scripts/augment_fuel.py
"$PY" scripts/train_yolo.py --data data/augmented-fuel/fuel.yaml --weights data/training/fuel-public-v1/weights/best.pt \
  --name fuel-aug-v2 --device mps --epochs 32 --batch 8 --imgsz 640
"$PY" scripts/export_yolo.py --weights data/training/fuel-aug-v2/weights/best.pt \
  --output-dir models/fuel-512-full --raw-full --width 512 --height 320
"$PY" scripts/evaluate_fuel.py --model models/fuel-512-full/best.onnx --data data/augmented-fuel
```

The second stage uses the 44 training photos and 144 train-only composite images including 36 negatives. At confidence 0.50 and IoU 0.50, the exported model recovered **22 of 23** labeled balls with zero extra boxes on nine validation photos from the same venue. It found 3/3 on single-ball photos and 19/20 on multi-ball photos. It also produced zero boxes on 32 artificial distractor frames. Those results guided model choice and do not estimate deployment performance. The 512 × 320 full head outputs 1 × 5 × 3,360. It preserves the 512 × 288 image content at 720p and removes 192 rows of square padding. At 1280 × 800, all 320 rows carry image content. The image scale is unchanged. The active pipeline has no fixed detection count or TopK operation. Resolution, occlusion, confidence, suppression and transport capacity still matter. See the [two-camera results](FUEL-BENCH.md) for the matched comparisons and distant-ball limitations.

For real footage repeat training with `--data data/team-v1/fuel.yaml`, `--weights data/training/fuel-aug-v2/weights/best.pt` and a new name. Export a new model folder, evaluate with `--data data/team-v1` and compare against the original on the same team validation groups. Freeze model and thresholds before the final test. Inspect counting errors in dense clusters, per-range recall, empty-frame false alarms and p95 position error. Rebuild and measure TensorRT on the actual Jetson. The public evaluation bundle deliberately accepts only the pinned public split. Never silently replace those reference photos with team data.
