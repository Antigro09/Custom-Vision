# Robot detection and FUEL speed

If we drive toward a ball that's sitting still, the ball gets bigger in the image. Its field speed should still read zero. That's the first test I'd run.

## What we have now

- The Jetson runs FUEL detection. A valid stereo match gives a 3D measurement in robot coordinates at capture. A cluster can have one preview box. A union box has no individual depth or speed. Keep individual measurements where the geometry is trustworthy. Keep the Orange Pi on tags.
- DepthWatch reuses the disparity map and raised surfaces already computed for obstacle checks. On the metric stereo pipeline the preview and dashboard status can show **robot-sized obstacle**. The proposal uses a 0.35–1.55 m visible lateral span and at least 0.16 m of vertical extent. These are adjustable research assumptions in pickup.py. A wall, bin or person can fit. A partially visible robot can fail them.
- The preview's depth_candidates contain a left image box, visible span and observed face coordinates at capture. They disappear with an invalid return. These diagnostics do not enter the canonical object list, robot labels, or pickup stream. The existing obstacle discs and close-return checks run independently. Missing disparity is unknown.
- Java associates admitted observations by class after projecting with the pose at capture. [MotionReadout](https://github.com/Antigro09/FRC-World-State/blob/main/docs/MOTION.md) exposes separate fuel() and robots() lists. The latter requires independently qualified metric robot observations. The current FUEL model and depth candidates alone cannot supply those.

## How to get a real robot label

[Robot training, clip splits, labels, calibration commands and stereo validation](ROBOT-STEREO.md)

Keep the fast FUEL pipeline while collecting robot data. Start with a separate small detector on rectified left RGB frames, with a single class called robot. Compare it later with a shared two-class backbone on the Jetson. Running a second network every frame may cost too much. Measure camera-to-output p95 and robot recall before choosing. The present FUEL-specific native decoder and yellow stereo matcher must stay on their supported profile.

1. Record original left/right views at matching timestamps and keep intrinsics, measured baseline, mount revision, camera clock mapping and robot odometry. Include two passing robots, occlusions, turns, side and rear views, both bumper colors, partial robots, walls, stacked totes and empty frames. Split by recording session and robot before sampling frames. Start with about 1,000 varied labeled frames and review the missed cases. That is a pilot target.
2. Put left images in images/train and images/val and matching stems under labels/train and labels/val. Draw one tight box per visible robot, including bumpers, with consistent partial-object rules. For a robot-only dataset a row like `0 0.52 0.61 0.28 0.30` gives class, normalized center x/y, width and height. Follow the [YOLO dataset format](https://docs.ultralytics.com/datasets/detect/). Empty scenes are useful negatives.
3. Match boxes and raised stereo points from the same pair. Use the visible bumper face over multiple points, reject inconsistent depths and retain the conservative obstacle envelope. A visible face is offset from the chassis center. Calibrate that offset and its uncertainty before using a center estimate. A box without range stays a pixel observation. Keep unclassified obstacles.
4. Use a separate robot geometry policy, source identity and calibration binding. The current Java adapter checks target plane per source. Feeding robot returns into the FUEL-height policy can reject a whole packet. Keep the two clocks aligned and order admitted frames by mapped capture time. Verify robot recall, false positives per minute, distance error, identity switches and time from capture to first usable result.

## How to measure speed

Keep one row per observation, including misses as missing coordinates, never zeros. A suggested offline CSV header is

```csv
session,pair_id,capture_us,track_id,label,observed,x_robot_m,y_robot_m,std_m,ego_x_m,ego_y_m,ego_yaw_rad,contact,pickup_confirmed
```

Use a common clock and local field origin. Transform with capture-time odometry using [WPILib axes](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/geometry/coordinate-systems.html). Field position equals robot position plus the yaw-rotated relative measurement. A time series gives field velocity. A single box does not give ground speed.

For the first trial, use floor marks and a fixed overhead reference video with a visible sync event. Record stationary balls while moving the camera, then straight rolls at several speeds, bumps, edge misses and intakes that push pieces away. Try 20 rolls per surface and direction as a starting point. Fit deceleration from unimpeded roll segments. Measure post-contact velocity separately. Keep the reference measurements independent of the camera being scored.

Report speed error and 300 ms position error by speed, distance, delay and time since last observation. Measure how often the stated allowance actually contains the outcome. Evaluate on whole held-out sessions. Keep recordings, calibration and weights outside Git. No hardware speed or trained robot-class result is claimed here.
