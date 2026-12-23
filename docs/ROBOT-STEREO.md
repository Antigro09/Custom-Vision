# 1086 • How I'd train robot detection

I'd run [one shared detector](JOINT-DETECTOR.md) on the undistorted color image from the [OAK-D S2 fixed focus](OAK-D-S2.md) and keep the FUEL-only model as the control while we qualify it. Stereo answers how far away the visible surface is. Tracking answers how fast it moves. That gives us three separate tests when something goes wrong. We can start labeling ordinary color video today.

See [the public robot detector pilot](ROBOT-PILOT.md) for the first Mac training run, data sources, scoring commands and limits.

## What to bring back from practice

1. **Pilot target — 1,000 reviewed frames.** Aim for ten independent session groups of five 20-second clips each. Sample one frame per second, then replace near-duplicates with more interesting frames from the same group. Target 750 with robots and 250 empty or misleading scenes. Keep the complete clips for tracking. Start with a few clips now, then seek different robots, practice sites and days. Two cameras looking at one run belong to one group.
2. For each group record (a) approach and recede, (b) cross from either side and turn sharply, (c) two passing robots with occlusion, (d) the camera moving past a stationary robot and loose or clustered FUEL, and (e) difficult negatives like a cart, boxes, a wall, field elements and reflections. Include near edge crops, partial bumpers, blue and red, bare practice robots, different heights, lighting and motion blur. Keep bystanders out where possible. Label robots of either alliance as the same class.
3. Split **before** extracting frames. Aim for 7 groups training, 1 validation and 2 untouched test, roughly 700/100/200. Keep all connected takes from one session together. Reserve at least one unseen chassis and venue for test. If one robot is all we have, say same-robot pilot and reserve another day. Never split eyes, adjacent frames or augmented variants across sets. Record the split manifest, then freeze it. Add difficult misses from new training sessions only.
4. Record at native resolution at the actual mounted pitch. Get near, medium and far views, around 1, 2, 3, 4 and 6 m if space permits. Keep 30 FPS or the validated camera rate. Use the original timestamped sequence for motion. The sparse frames feed the detector.

## Files and labels

For the S2, label the 1280 × 720 RGB stream. Save registered 16-bit depth in millimeters separately with the RGB and depth timestamps, sequence, camera projection ID and mount ID. Use a matching stem for the image and its labels. For example, keep `rgb/000742.png`, `depth/000742.png` and `labels/000742.txt`. Keep depth lossless. Group a cluster only after detection. A FUEL annotation still describes one visible ball. The left/right file layout below is for earlier raw stereo datasets.

Keep the following private under data/left-joint-v1. Each stem identifies session, clip and pair. This example has one FUEL ball and one visible robot. Put a tight box around the visible chassis, mechanisms and bumpers. Clip at the image edge. Label each distinguishable robot separately. Avoid guesses behind occluders. Quarantine ambiguous frames for review. For verified negatives save an empty label file. Label each visible FUEL ball individually. Group only for the preview. If either class is missing annotations, keep the frame out of this fully labeled dataset. The earlier robot-only pilot used class 0 for robot. Remap it to 1 before combining sources.

```text
raw/day03/cross01/pairs.csv
raw/day03/cross01/left-000742.png
raw/day03/cross01/right-000742.png
images/train/day03_cross01_000742.png
labels/train/day03_cross01_000742.txt
images/val/      labels/val/
images/test/     labels/test/
joint.yaml
```

```text
0 0.2800 0.7100 0.0450 0.0720
1 0.5200 0.6100 0.2800 0.3000
```

The [Ultralytics detection format](https://docs.ultralytics.com/datasets/detect/) uses class ID, center x, center y, width and height normalized to the saved image. Annotate at full resolution after rectification. A double-width left/right composite is never a training image. A regular webcam clip can supply appearance examples, with depth marked unavailable. Count results from the deployed left eye separately. Review the first 100 labels together before finishing the rest.

Example joint.yaml, with path set to the local absolute dataset directory

```yaml
path: /absolute/path/to/data/left-joint-v1
train: images/train
val: images/val
test: images/test
names:
  0: fuel
  1: robot
```

## Fine-tuning on fully labeled home footage

On the training Mac, use the pinned export environment and trusted local joint YOLO26n checkpoint. Run in Custom-Vision. Use device 0 on a compatible training NVIDIA workstation. Keep JetPack libraries alone. Use a fresh run name per experiment.

```bash
.venv-export/bin/python scripts/train_yolo.py --data data/left-joint-v1/joint.yaml \
  --weights data/training/joint-v2/weights/last.pt --imgsz 512 --epochs 60 --batch 8 \
  --device mps --name joint-left-v1
```

Start with the best validation checkpoint in data/training/joint-left-v1/weights. Tune confidence and suppression on validation by near-robot recall and false alarms per minute. Compare 640 and 512 input on identical clips. Freeze the model, preprocessing, thresholds and depth gates before opening test. Count a multi-frame robot as a track as well as per-frame detections. Report recall by range, occlusion and bumper color, false positives per minute, longest missed crossing, ID swaps, and time to first useful range. Track near misses manually. A thousand frames is a pilot budget. Add 250–500 distinct hard examples per round until new sessions stop exposing repeatable gaps.

This command trains RGB appearance only. Use the regular trainer here only when every visible instance of both classes is annotated. For partially labeled archives use [the masked training recipe](JOINT-DETECTOR.md). The joint model uses 0 for FUEL and 1 for robot.

## Stereo and measured truth

For the S2 use the [device check](OAK-D-S2.md#measure-before-using-robot-coordinates) and export the effective RGB projection. Skip the raw UVC calibration steps below.

### Earlier dual USB cameras

First check whether the USB camera supplies two hardware-synchronized streams or one left-first packed stream. Confirm the clock, eye order and actual UVC modes. The example below assumes separate synchronized MJPEG devices, 1280 × 800 per eye at 30 FPS and a board with 9 × 6 inner corners and measured 25 mm squares. Substitute the actual values. For packed capture omit --right and use the total frame width. Use [the calibration procedure](FUEL.md) with the board at different distances, tilts and edges. Recalibrate whenever resolution, crop, focus or mount changes affect the geometry.

```bash
.venv/bin/python -m custom_vision.stereo_setup capture --left /dev/video0 --right /dev/video2 \
  --width 1280 --height 800 --fps 30 --skew-ms 2 --count 40 --interval 1 --output data/board01
.venv/bin/python -m custom_vision.stereo_setup calibrate --input data/board01 \
  --cols 9 --rows 6 --square-m .025 --output calibration/board01.json
```

The board utility saves spaced pairs and host-read times. For continuous motion evaluation we still need a synchronized video recorder with device exposure times and odometry on a common clock. Retain missing pairs and their reasons. Keep raw views or lossless paired video, intrinsics, distortion, rectification, baseline, left-eye mount and calibration ID. Keep per-frame timestamps even for variable-rate video. A suggested private manifest is

```csv
session,clip,pair_id,left_file,right_file,left_us,right_us,clock_map_id,calibration_id,mount_id,ego_x_m,ego_y_m,ego_yaw_rad,valid,reason
```

For test truth, use a measured floor grid and independent time-aligned overhead video. For static checks measure to the same bumper face that the camera sees. Sample left, center and right at each distance and at several yaw angles. Repeat moving passes and independent rolls. Never train or score against the stereo system's own range as truth. Save reference rows like

```csv
session,clip,pair_id,track_id,class,visible,occluded,face_range_m,center_x_m,center_y_m,vx_mps,vy_mps,contact,source
```

1. Rectify once. Check delayed or mismatched pairs, vertical residuals and horizontal disparity sign. The existing calibration checks include p95 vertical mismatch at most 1 px. Validate actual moving pairs separately. A 2 ms skew limit is a starting test, not proof of synchronization.
2. Detect robots on the left. Undo letterboxing before sampling corresponding disparity. Within each box use a coherent raised surface near the bumper. Reject floor, gaps, isolated foreground balls, background and inconsistent right-to-left matches. Compare a robust median and median absolute deviation within the component. Record valid fraction, dispersion and age. A partial robot may only support a nearest-surface obstacle.
3. Use [OpenCV stereo reprojection](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html) with the calibrated Q matrix. For aligned principal points, horizontal disparity d in pixels gives optical Z = fx × baseline / d. One-pixel range sensitivity scales as Z² / (fx × baseline). Validate bias, p50/p95 absolute error and valid fraction **by distance**, including misses. Keep a no-range box if uncertain. Missing depth is unknown. Retain the independent clearance check for every obstacle even when classification fails.
4. Transform the measured surface into robot coordinates with the rectified left-eye mount, then into local field axes with the pose at capture. The visible face can move as the robot turns in place. Estimate a chassis center only with a validated footprint and orientation, otherwise retain the occupied surface and uncertainty. Keep separate robot and FUEL geometry. Never apply the ball-height model to a robot.
5. Use capture-time histories to estimate velocity separately by class. [Record stationary passes, rolls and impacts](MOTION.md), and measure 300 ms FUEL and 320 ms opponent forecast errors against the overhead reference. Fit rolling deceleration using only unimpeded segments. Fit contact response separately. The simulator's 2.2 m/s² is a starting prior.

## What would convince me to use it

Replay the held-out full clips with the detector and depth pipeline together. Compare the current FUEL-only pipeline with the shared two-class model on the same clips. The paired specialist models serve as a desktop accuracy reference. Measure end-to-end capture-to-receipt p50/p95, dropped frames, peak memory, thermal behavior and FUEL recall on the actual Jetson, with tags handled by the Orange Pi.

My first bench targets would be at least 95% visible-robot recall inside 3 m, p95 face error below 15 cm there, no missed close crossing in the recorded test, and no more than one percentage point of FUEL recall lost. Include sample counts and longest outage. These are proposed thresholds for another bench test. Real clearance must account for measured braking, latency, uncertainty and blind spots. Keep it in passive logging until robot tests support a separate decision to enable motion.
