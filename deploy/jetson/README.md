# 1086 • Jetson object station

For the robot use the [fixed-focus OAK-D S2 guide](../../docs/OAK-D-S2.md). The installed V8 service waits for the S2 over USB 3. It uses the camera's aligned depth with no Jetson disparity step. The optional activation script changes that service only when explicitly invoked. The webcam tools below remain available for bench checks.

## Original evaluation bundle

This private evaluation bundle targets a Jetson running JetPack with CUDA and TensorRT 10. It leaves the existing NVIDIA installation, active workspace, PhotonVision and all system services alone. It contains a static ONNX export, browser, 9 public validation images and labels for FP16 comparisons, stereo tools and example profiles. No robot motion is possible through the bundle's test commands. Run on the test bench first.

## One Brio 101 for AprilTags and FUEL

With the Jetson engine installed as described below, plug in the Brio and run
`./deploy/jetson/device.sh brio`. This starts a local, pixel-only bench session at
[the dashboard](http://127.0.0.1:5801/) with NetworkTables disabled. The first
launch copies `config/jetson-brio.yaml` to `config/brio-local.yaml`. If the capture
node differs from `/dev/video0`, edit the source for both pipelines in that copy.
Check camera modes and controls with `v4l2-ctl --list-formats-ext --list-ctrls-menus`.
Other webcams may expose different controls.

To add the three desktop shortcuts in a fresh extracted bundle, run
`./install-desktop.sh` as the desktop user with `JETSON_PYTHON` set as below.
It creates local profiles for both detectors, tags alone and FUEL alone.
Existing profile edits survive reinstall. Run `./launch.sh both` to use the
same launcher from a terminal. The launcher verifies the local engine checksum.
Without an engine or checksum it labels the color-only fallback explicitly.
Save changes in the mode you plan to use. The two tabs within a mode share
exposure. The `brio` terminal command keeps a separate `brio-local.yaml`.

The desktop installer builds the detector, pose solver, FUEL decoder and CUDA preprocessor. The CPU detector requires
CMake, a C compiler and `pupil-apriltags==1.0.4.post11`. Its build checks the
source archive and keeps the result in `build/pupil`. For an offline build set
`PUPIL_SOURCE_ARCHIVE` to a local copy of the pinned source archive.
The CPU solver needs a C++17 compiler, pybind11, pkg-config and OpenCV 4
development files. The CUDA kernel needs the JetPack version of nvcc.
No system libraries are replaced. To return to the installed Pupil binding,
disable `recover_tags`, `batch_pose` and `optimized_pupil` together.

* `optimized_pupil` borrows the grayscale input for one synchronous scan. It
  shares work with the caller and builds the bit correction table for the
  configured Hamming limit. Every frame still receives a full scan.
* `recover_tags` tries a second threshold on rejected tag36h11 candidates.
  It uses the interior cells to estimate the two brightness levels, keeps
  only exact matches and scores contrast on the original samples. An eligible
  missing ID can also trigger one bounded full-resolution crop when the
  detector has used less than 23 ms. Recent centers only choose a search area.
  Every returned tag must decode in the current image. A match in the
  native timing counters can still be filtered by the configured margin.
* `batch_pose` solves all accepted tags in one CPU call when the profile has
  matching intrinsics and 3D enabled. It retains both square pose solutions
  and the reprojection checks. A camera-relative pose can still be ambiguous.
* `cuda_preprocess` uses a CUDA graph to turn 1280 × 720 or 1280 × 800 BGR into
  a 512 × 320 or 512 × 512 FP32 RGB tensor. A deterministic image must match
  OpenCV at every tensor element before the camera opens. Unsupported shapes
  use standard preparation. Without nvcc, disable this option and TensorRT
  still runs on the GPU.

## Two independent USB cameras

For bench testing, put the calibrated Brio in the **front_tags** tab and a
second color webcam in **intake_objects**. Both views share the same dashboard.
**Single view** hides the second preview. **Both cameras** restores it. Select
a tab to change that camera's settings. These webcams are independent, so no
stereo depth or field pose is available from this arrangement.

**Pipeline health → Download last 10 s** exports CSV rows from the active
camera histories. Each row represents one processed frame. The file contains
timing, frame IDs, counts and reader skips without images or USB identifiers.
Use `fuel_members` for estimated balls and `detections` for returned boxes.
`refine_regions` counts crops in the extra pass and `refine_ms` measures its
cost. `extra_fuel` is the change in estimated members from that pass.
`jpeg_rejects_total` counts rejected compressed frames for this reader.
An empty cell means unavailable. A disconnect or runtime restart clears the
affected history. The skipped-frame counter is cumulative for the current
reader. Use differences over a continuous interval. The GPU step includes
preparation, inference, synchronization and copies. Processing latency starts
after USB delivery and JPEG decoding and ends before dashboard drawing and NT.
A camera-relative tag solve says nothing about absolute field-pose accuracy.

Start with a tested `config/both-trt.yaml`. Choose a stable first source on both
tabs before splitting the profile. Use the actual second camera's V4L2 path.

```bash
ls -l /dev/v4l/by-id/
"$JETSON_PYTHON" deploy/jetson/camera_profiles.py --second-camera /dev/video2
./install-desktop.sh
./launch.sh dual
```

The command creates `config/dual-trt.yaml` once and enables a **Two cameras**
desktop shortcut. Use a by-id path instead of the example index if available.
The second camera starts with auto exposure on and dynamic frame rate off
where supported. Check its controls before running. For the bench screen the
measured C310 readback was 55 ticks (5.5 ms), with manual gain 112. The Brio
used 24 ticks (2.4 ms). Set exposure using the manual exposure panel and
set `camera.controls.gain` only if supported. The app rechecks the
manual shutter automatically after capture starts.
Manual gain is latched with a temporary adjacent step before restoring
the requested value. Retune in field lighting.

For a color V4L2 MJPEG input, optional `camera.native_mjpeg: true` uses the
Jetson's libjpeg-turbo and C++17 headers. The launcher attempts the build.
Without the extension or raw delivery the app reports an OpenCV fallback.
The `capture_decode` status reports decoder time and cumulative padding events
at restart markers or a complete end of image. Other stream errors reject
the frame. The reader retries one damaged packet with a fresh capture.
Repeated corruption follows the normal camera recovery path. Decode time
precedes the host processing timer.

With `settings.group_fuel: true`, a pile gets one image box and a visible
member estimate. Separate balls retain individual boxes. The full head sends
every qualified candidate to suppression before image grouping. The native
decoder combines nearby detections before Python allocation. Stereo, metric
and mask pipelines keep individual observations and only group the preview.

New dual profiles can enable `settings.refine_small_fuel` for the raw,
single-class head. Small candidates may trigger one more inference with all
suitable crops packed together. For the screen test we also enabled
`settings.check_fuel_shape` to reject some yellow impostors. That filter
can miss balls in unfamiliar light. Try both states using the camera and
lighting of interest. Both controls are optional. See the two-camera
measurements in `docs/FUEL-BENCH.md` in the source checkout.
A new camera, changed resolution or different mounting position requires
checking calibration again.

### Other MJPEG cameras

Run `./launch.sh color-720` or `./launch.sh color-800` to use both pipelines.
Run `./launch.sh mono-720` or `./launch.sh mono-800` for grayscale AprilTags
only. Each mode uses 1280 pixels of width and requests 30 FPS. These profiles
require MJPEG over V4L2 and start without camera-specific controls or
calibration. Check the advertised video modes first. A raw Y8 device or two
synchronized stereo cameras need a matching capture profile.
Select the exact lens, mode and resolution for calibration. Changing a shared
camera or image dimensions from the dashboard detaches its old lens model.
The original calibration file remains on disk.

Both tabs share one 1280 × 720 MJPG stream at 30 Hz. Two V4L2 buffers let the
driver capture during dequeue. The application keeps only the newest frame.
With `parallel_pair` enabled, Pupil runs on CPU alongside TensorRT on the GPU.
Both receive the same frame ID and timestamp and finish before another pair starts.
The 640 px preview is a separate, demand-driven JPEG. Its refresh rate can be
lower than the one-second processed FPS shown beside the live image. Check
the ten-second timing window for slow frames and skipped images. Host
latency starts when capture has returned the decoded image. It excludes sensor
exposure, USB transfer, capture decoding, preview and the network.

Under the live image, turn off **Auto exposure** to adjust the slider or type
milliseconds and press Enter. The camera's reported value is saved for both
tabs without restarting. A frame-period limit caps manual requests at 33.3 ms
at 30 Hz. The Brio template disables dynamic frame rate in auto mode. The
image can get darker in low light. For motion, start around 5 ms in good light
and check blur, tag reads and FUEL detection against the same scene. Short
exposure reduces blur but cannot eliminate rolling-shutter distortion. This
control is unavailable on synchronized stereo or timing-verified profiles.

## Screen calibration and tag checks

For a quick acquisition test, open [the offline tag board](../../tools/tag-board.html)
on a laptop. It has no network dependencies. Select IDs 3–8 or 16–21. Switch
between zero, one, three and six targets with the number keys. Rotate or
resize them to check oblique reads and motion between frames. A rotation here
is in the display plane. To test a real change of viewing angle, move the
camera. The display pixel count does not determine a physical size. Measure
the black edge after changing the layout, then set the corresponding tag
width before using reported distances. Use blank intervals to check for
lingering results.

For intrinsic calibration on the Mac, use the compiled target without a browser zoom or projector.
Press Escape to close it. For the checkerboard, + and − change its size.
Keep the entire board visible, pause between moves and cover the corners.
Use several tilts in both directions. The screen must be flat and its pixels
square. This fits lens intrinsics only.

```bash
mkdir -p build
swiftc tools/CameraTarget.swift -o build/CameraTarget
build/CameraTarget
```

On the Jetson, close the running camera dashboard first. Use the same Python
environment, working directory and camera profile as the launcher.

```bash
python -m scripts.screen_calibration --config config/both-trt.yaml \
  --output calibration/new-lens.json --corners build/checkerboard.json
```

The program stores corner coordinates only. It checks board coverage and tilt,
fits a pinhole model with fixed k3, and tests withheld views in five folds.
Refit saved points with `--input build/checkerboard.json` in place of
`--config` and `--corners`. The command never activates a calibration.
Load the resulting JSON into the AprilTag pipeline, select 3D and enter the
measured **black outer edge** in meters. On-screen tags are generally much
smaller than field tags. Restore the physical size before using field prints.
Measure distance independently and check several angles before robot fusion.

To show six tag36h11 targets, run the following from the Mac checkout.

```bash
python -m scripts.benchmark_tags --export build/targets
echo 6 > build/display.txt
build/CameraTarget build/display.txt build/targets
```

Write `0`, `1`, `3` or `6` to the display file to change the count, or
`CLOSE` to quit. Four fields set count, size fraction, horizontal offset in
screen points and in-plane rotation in degrees. For example, `6 0.3 -5 12`
makes the six targets smaller and rotates them. The viewer also accepts an
optional photo path, then an optional first ID matching `--first-id`.
On the Jetson, `python -m scripts.benchmark_tags --height 800 --cases 60`
compares identical rendered frames with recovery off and on. It reports
incorrect IDs, lost baseline detections, blank-frame results and timing.
Run the same check at 720. This test never opens a camera or uses NetworkTables.

For an actual USB camera, close the dashboard first and use a profile with
the measured tag size and correct lens. The profile command opens the camera,
turns off the dashboard and NetworkTables, and saves numerical results only.

```bash
./deploy/jetson/device.sh profile --config config/both-trt.yaml --warmup 75 \
  --frames 900 --report build/six.json --expected-tags 16 17 18 19 20 21
```

Keep the scene fixed. An empty `--expected-tags` tests an empty scene.
The report separates missed, duplicate and unexpected IDs from valid camera
poses, and separates tag scan time from pose time. Include delivery rate and
the number of expected observations when comparing runs.

## Bring-up

On the Mac, rebuild with `.venv-export/bin/python deploy/jetson/package.py` from Custom-Vision. The default bundle needs the full 512 × 320 export and evaluation in `models/fuel-512-full` described in the project's FUEL guide. Copy the archive and its adjacent checksum to a **new** directory on the Jetson. Use an existing JetPack environment with system site packages, OpenCV, NumPy, PyYAML, NTCore and NVIDIA's TensorRT. Keep the installed Jetson Torch and GPU libraries. If NTCore is installed only in the user site, run `./deploy/jetson/device.sh nt-local` once to reference just the matching NTCore, WPINet and WPIUtil packages. It leaves the rest of the user site disabled. No Torch import is needed for inference.

```bash
sha256sum -c 1086-fuel-jetson.tar.gz.sha256
test ! -e 1086-fuel-jetson && tar -xzf 1086-fuel-jetson.tar.gz
cd 1086-fuel-jetson
export JETSON_PYTHON="$HOME/Documents/Custom-Vision/.venv/bin/python"
./deploy/jetson/device.sh verify
./deploy/jetson/device.sh check
./deploy/jetson/device.sh inspect
./deploy/jetson/device.sh engine
```

`check` loads the color pipeline without opening a camera. `inspect` needs v4l2-ctl. `engine` builds on the actual Jetson using FP16 kernels, static batch one and 256 MiB of builder workspace by default. It compares per-image TP/FP/FN counts and group-level synthetic alarm counts using identical preprocessing, a confidence cutoff of 0.50, NMS IoU of 0.45 and match IoU of 0.50. It also pairs each detection with one laptop detection from that image, maximizing total overlap. It prints the worst center displacement in source pixels and requires every pair to reach 0.80 IoU. A discrepancy blocks installation of that candidate. Check `models/fuel-512/best.trt.json`. This checks export consistency only. Validate timing, depth, accuracy and generalization with the team camera. Keep TRT engines local to their exact build environment.

Start with the delivered camera modes. Cover the left lens alone and check which panel goes dark. Confirm color, left-first ordering and common exposure timing using a moving target. Different USB device nodes can also be metadata nodes. One packed device uses the full combined width and `sbs_left_first`. Two hardware-synchronized devices need genuine overlapping views, a common monotonic device clock and `dual_v4l2` with per-eye width and a right source. A 2 ms skew limit is a starting check. A packed image alone cannot prove simultaneous exposure. Do not use the rectified modes unless the captured output has been independently verified at that resolution. A monochrome view cannot run the yellow HSV matching method reliably.

Copy the pixel template, edit its camera section for the enumerated tuple and start with a local preview. Make a second copy from `jetson-track.yaml` for color-only debugging. Never open the same device from two applications.

```bash
cp -n config/jetson-track-trt.yaml config/local.yaml
# After editing source, stereo format, negotiated dimensions and fps
./deploy/jetson/device.sh view config/local.yaml
```

Tunnel from the laptop with `ssh -N -L 127.0.0.1:5802:127.0.0.1:5801 user@jetson`, then open <http://127.0.0.1:5802>. Stop the preview before profiling or recording. Use a new report filename for every run.

```bash
./deploy/jetson/device.sh profile --config config/local.yaml --frames 600 --report data/trt-01.json
"$JETSON_PYTHON" -m custom_vision.fuel_data capture --config config/local.yaml \
  --session d01-spread-01 --group d01 --scenario spread --split train --count 30 --interval 0.5
```

Compare **delivered FPS**, errors, dropped frames, p50/p95/p99 host latency, peak process RAM and the fraction of usable depth frames. A missing, stale or unknown corridor inhibits approach. Profile at least once warm and again after ten minutes under the planned power and cooling settings. Use `tegrastats` separately for shared memory, GPU and thermals. These timings omit exposure, USB transfer before read completion, Wi-Fi and roboRIO delays.

## Geometry and timing

Use `"$JETSON_PYTHON" -m custom_vision.stereo_setup capture --help` and `calibrate --help`. Record 30–50 distinct tilted board views across the field of view at several distances. Enter measured square size in metres and inner corner counts. Keep both eyes per view. The solver holds out every fifth accepted pair. Check vertical alignment and tape-measured depth separately on actual balls. Use only the matching resolution, lens order and mounting geometry.

The `jetson-stereo.yaml` template intentionally fails until the calibration, baseline, measured noise, ball diameter/height and rectified left-camera mount are supplied. Copy the tested TensorRT settings from the pixel template. Compare `sgbm` and `vpi_cuda` against the same scenes. Time the display-off run and separately test the live browser. Measure capture correction and its uncertainty independently before setting the verification flag. Only a measured local configuration should enable NT. Use `"$JETSON_PYTHON" -m custom_vision.practice config/local.yaml` for its revision. Changes to camera, optics, geometry, engine or guard settings require a fresh review.

## Java and experimental tag-free tracking

For the Java 17 robot library, run `./deploy/jetson/device.sh java config/jetson-track.yaml` or substitute your active local config. The tool prints the imports, camera name and configuration ID once the measured settings are complete. For a complete Java class, run `./deploy/jetson/device.sh java-class config/local.yaml > ObjectCameras.java` from the bundle root on the Jetson with the active configuration. The file belongs in `src/main/java/frc/robot/` on the laptop. Check the destination before redirecting to an existing file. A pixel-only profile supports observation. Set `networktables.enabled: true` and `networktables.java_stream: true` in the active file only when ready to send. The preview command deliberately disables the network. The normal runtime is `"$JETSON_PYTHON" -m custom_vision.app --config config/local.yaml` for a measured local file.

Optional `pickup.visual_odometry: true` in a working **metric stereo** config reuses the rectified grayscale and disparity buffers. It tracks up to 224 static features on the Jetson, fits motion between frames and accounts for the offset of the left camera from the drive center. Compare the same live setup with this option off and on using the profile command. Check `stereo_motion`, `vo_ms`, queue latency and drop counts. It requires neither AprilTags nor a trained movement model. Feature-poor floors, motion blur, moving foreground objects and calibration errors can cause drift or lost tracking.

In Java construct `new StereoOdometry(camera, tapedStart)` with the measured camera ID. Hold still while anchoring, then poll `update()` every robot cycle. After a loss, re-seed at a known pose while stationary or supply a checked odometry history. This gives a local track only. Keep wheel and gyro odometry primary and never add a relative motion chain as an absolute vision measurement. Continue to check the separate depth guard and planner even when a target has a valid position.

## Provenance

[Project516 public FUEL images](https://huggingface.co/datasets/project516/rebuilt-fuel-dataset) and [Ultralytics YOLO26n](https://huggingface.co/Ultralytics/YOLO26) are identified by the revisions in `PUBLIC-SOURCES.json`. Both list AGPL-3.0. This is a local prototype. Preserve source notices and review terms before distribution. The public photos came from a single venue. Only real, independently recorded stereo sessions can establish accuracy on this kitbot.
