# Team 1086 Custom Vision

[World Model Inspector and color camera driveway guide](docs/DRIVEWAY.md) · [Build a private Jetson add-on](scripts/package_driveway.py)

**[OAK-D S2 fixed focus on the kitbot](docs/OAK-D-S2.md)** · [V8 camera profile](config/v8-oak-d-s2.yaml) · [Check a known distance](deploy/jetson/check-oak-s2.sh)

The private Jetson setup now reads color and aligned depth from the S2. The camera computes stereo depth. V8 detects FUEL and robots on the Jetson. Start with camera-only results and measure the mount and timing before using robot coordinates. The existing public SD releases below predate this update.

**[Jetson SD v2](https://github.com/Antigro09/Custom-Vision/releases/tag/vision-sd-v2)** · [Orange Pi SD v1](https://github.com/Antigro09/Custom-Vision/releases/tag/vision-sd-v1) · [Prepare a card and connect the dashboards](deploy/images/README.md) · [Checksums](deploy/images/SHA256SUMS)

[Clone the six home projects and follow the data flow](docs/HOME.md) · [Run both detectors on the Brio](deploy/jetson/README.md)

The current kitbot splits the work. **Orange Pi 5** runs the [headless AprilTag appliance](deploy/orangepi/README.md), including the local dashboard. **Jetson** runs [stereo FUEL and obstacle perception](docs/OAK-D-S2.md) with optional TensorRT and CUDA. Start with [capture and training](docs/FUEL.md) and the [passive robot](../FRC-Swerve-Kitbot/README.md).

The [shared FUEL and robot detector](docs/JOINT-DETECTOR.md) has a private desktop comparison and a passive Jetson preview. See the [V3, V4 and V5 onboard comparison](docs/BALANCED-DETECTOR.md) for the one-pass model, FUEL accuracy, replay instructions and missed robots. The [V6 close-range comparison](docs/CLOSE-DETECTOR.md) covers low chassis, new 360° views and why V5 remains the first choice for passive testing. The [V7 tracking report](docs/DRIVE-DETECTOR.md) compares all three models on the same onboard footage and shows when the camera loses a robot behind its own intake. These candidates are separate from the released images.

[The V8 comparison](docs/OCCLUSION.md) covers partial obstructions, blur, continuous footage and the optional stereo handoff to the world model. [Jetson startup and latency](docs/JETSON_GPU.md) covers the private two-model Kitbot setup, the public FUEL card and how to check them after boot.

Start robot code with the [WPILib 2026 Java driver](../Custom-Vision-Java/docs/SEASON.md) and [offline replay](../Custom-Vision-Java/docs/Vision-Cameras.html). Print the actual camera declarations with `./deploy/orangepi/manage.sh java` or `./deploy/jetson/device.sh java config/local.yaml` on the appropriate machine. Use `java-class` in place of `java` to generate a complete `TagCameras.java` or `ObjectCameras.java` file. The bounded `camera_v1` observation is opt-in through `networktables.java_stream`. Existing JSON, POI and practice consumers can run alongside it.

The general application retains its existing AprilTag, object, segmentation, POI, calibration, preview and NetworkTables capabilities. CPU and GPU backends are selectable on supported platforms. Use the role-specific profiles for this robot. The older combined configurations below are available for separate development. Each camera processes the newest frame. Preview rendering runs separately on demand.

## Implemented

- **2D:** tag IDs, corners, calibrated bearings (nominal FOV fallback explicitly marked).
- **3D:** calibrated single-tag PnP, ambiguity and reprojection checks, camera- and
  robot-relative tag transforms, and adjustable 3D box/axis preview overlays.
  Optional custom CUDA IPPE/refinement is selectable independently of detection;
  the same pose-device setting controls joint MultiTag and pose fallbacks.
- **POI aiming:** configured tag-relative 3D offsets with current-frame angular
  bearings, quality checks and NT4 topics; independent of field maps and odometry.
- **MultiTag:** a CPU or custom CUDA joint solve using uploaded WPILib field
  coordinates, whole-tag outlier rejection and field camera/robot poses. Robot poses require measured
  camera mounting extrinsics. Individual PnP is skipped when a joint solve suffices,
  except when POI aiming needs an independent tag observation.
- **Browser setup:** camera mode tuples, driver-reported UVC controls, calibration
  and field JSON uploads, measured mount, 2D/3D, decoder settings, and independent
  preview resolution, FPS, quality and 90° rotation. Processed FPS, latency and
  stage times are displayed separately. Saving validates and restarts
  the runtime; old targets are invalidated during reconfiguration.
- **NT4:** coherent versioned JSON per frame, synchronized server timestamps when
  available, pose convenience topics, boot identifiers and freshness watchdogs.

YOLO26 detection and instance segmentation now run through TensorRT, with
calibrated object ranging, track IDs, current-frame selection and intake-offset
approach coordinates. The default profile includes a disabled future color-camera
pipeline; `config/objects.yaml` is the dedicated object-Jetson template. Supply the
trained model, real camera calibration and measured geometry before enabling it.
See [object setup](docs/objects.md) and [the ROS/box/segmentation decision](docs/ROS_AND_OBJECT_DESIGN.md).

## Start on this Jetson

```bash
cd /home/jetsonorin/Documents/Custom-Vision
./scripts/setup_jetson.sh
# First setup only, if local.yaml does not exist:
cp -n config/vision.yaml config/local.yaml
.venv/bin/python -m custom_vision.app --config config/local.yaml --check
.venv/bin/python -m custom_vision.app --config config/local.yaml
```

Open `http://<jetson-address>:5801` from a laptop on the robot LAN. Port 5801 avoids
this Jetson's existing PhotonVision on 5800. `--headless` disables the web server;
`--no-nt` disables robot publication. `--check` validates configuration/backends
without opening cameras or contacting the robot.

The default profile enables `front_tags`; `rear_tags` is ready but disabled until
a second camera is attached. Set stable `/dev/v4l/by-id/...` sources, upload real
calibration and field layout, and enter the measured robot-to-camera transform.
The default NT root is `/CustomVision/jetson-tags`. Use different roots for different
Jetsons. This is a documented custom protocol, not a PhotonLib drop-in replacement.

## Hardware and speed

The supplied OV9281-class Swyft/Arducam is monochrome, global shutter, USB 2 UVC,
**MJPEG only**, 1280×800 up to 120 FPS, 81° × 52° FOV, with a fixed-focus lens.
120 FPS is a camera specification, not verified pose throughput. Intrinsics cannot
be inferred accurately from its factory focus description or nominal FOV.

The C++ build privately pins AprilTag 3.4.5, uses CPU-specific release optimization,
releases Python's GIL, avoids nested OpenCV thread pools, and provides optional
CUDA preprocessing, CUDA detection and custom CUDA single-tag and joint MultiTag PnP. See [native build details](native/README.md)
and [the performance report](docs/PERFORMANCE.md) for the measured paths and limits.
CUDA must be selected explicitly and passes capability validation; it never silently
falls back to CPU PnP. CUDA pose supports 4/5/8-coefficient pinhole distortion
and up to 256 observed mapped tags per joint solve. Coordinate transforms, POI
projection, NetworkTables, UI and default camera JPEG decoding still use the CPU.

The initial target is **12–24 ms camera-to-robot latency**, subject to measurement.
No physical cameras were available during implementation. Synthetic compute timings
exclude exposure, USB transport, capture decode, networking and robot scheduling.
No claim of outperforming PhotonVision or Limelight is made without the same live
scene, cameras, calibration, quality thresholds and timing method.

## Verify and explore

```bash
.venv/bin/python -m pytest -q
.venv/bin/python scripts/smoke_test.py
.venv/bin/python scripts/smoke_objects.py
.venv/bin/python scripts/benchmark_apriltags.py --backend native --cameras 2
# Actual GPU cases explicitly skip without a CUDA build/device:
.venv/bin/python -m pytest -q -ra tests/test_cuda_pose.py tests/test_cuda_multitag.py
.venv/bin/python scripts/demo_apriltags.py --port 5802
# Run separately on the same port for the object geometry demo:
.venv/bin/python scripts/demo_objects.py --port 5802
```

The AprilTag demo serves an explicitly synthetic three-tag field scene at
`http://127.0.0.1:5802`, with NetworkTables disabled. Its files are under ignored
`data/apriltag-demo/`; it does not replace production calibration. The smoke test
checks 2D, single-tag and multi-tag localization through synthetic MJPEG video,
including clearing all targets at shutdown. Desktop CI builds the CPU native module;
Jetson tests additionally exercise available CUDA and TensorRT hardware.
The object demo uses three rendered ball candidates with known coordinates and
always disables NT. It tests geometry and controls, not neural-model accuracy.

## Setup guides

- [Camera modes and exposure](docs/cameras.md)
- [Intrinsic calibration](docs/apriltags.md)
- [Guided chessboard calibration and saved-image diagnostics](docs/guided-chessboard-calibration.md)
- [Field coordinates, mounting and MultiTag](docs/localization.md)
- [Tag-relative POI aiming, FPS and CUDA PnP](docs/POI_AND_CUDA_POSE.md)
- [September 20 Jetson verification and paired CUDA measurements](docs/CUDA_VERIFICATION_2026-09-20.md)
- [Browser controls](docs/dashboard.md)
- [NetworkTables contract and future robot integration](docs/networktables.md)
- [Object geometry and tracking](docs/object_geometry.md)
- [YOLO26 export and training tools](docs/yolo_exports.md)
- [Performance measurements and live acceptance procedure](docs/PERFORMANCE.md)
- [Latest pose optimization and paired measurements](docs/POSE_OPTIMIZATION_2026-09-20.md)
- [Setup status](docs/SETUP_REPORT.md)

A user service is installed but disabled. After configuring connected cameras:

```bash
systemctl --user enable --now custom-vision
journalctl --user -u custom-vision -f
```

The service normally requires a login. Boot without login needs administrator-enabled
lingering; that has not been configured. Keep one owner per camera. The existing
PhotonVision service has been left running.

Dependencies are isolated in `.venv` with access to JetPack system libraries. Setup
preserves working CUDA/TensorRT/PyTorch. Python 3.10 and the installed compatible
PyNTCore provide NT4; a Python upgrade is unnecessary for this implementation.
Real calibration, datasets, model binaries, builds and credentials are ignored by Git.
[PROJECT_MEMORY.md](PROJECT_MEMORY.md) preserves team decisions for future work.

### Robot detection confidence

Custom Vision reports a robot only at confidence ≥ 0.50 across live object pipelines, including temporal recovery. A higher configured threshold can still apply. The shared decoder retains lower scores internally to associate tracks and preserve FUEL sensitivity. A weak box cannot produce a robot depth observation. In single-camera practice, unresolved evidence can still stop an approach. Independent depth obstacle checks remain active where configured. Lower recall for blurred or partially hidden robots is possible. Historical detector benchmarks use their original thresholds.
