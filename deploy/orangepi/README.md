# Orange Pi 5 · headless AprilTag station

The ready-to-flash local artifact is `build/orangepi/1086-tags-orangepi5-arm64.img.xz` in Custom-Vision. This is the team's custom application on [Armbian for Orange Pi 5](https://www.armbian.com/orangepi-5/), built for the **plain Orange Pi 5**. Other boards, including 5 Plus, require their own verified boot image. There is no Jetson inference engine or CUDA requirement on the Pi.

## RK3588S detector and measurements

The SD build checks the pinned AprilTag 3.4.5 sources before applying [the Orange Pi optimizations](../../scripts/optimize_orangepi.py). NEON processes 2× subsampling, tile extrema, neighborhood filtering and thresholding. Scalar tails preserve odd image dimensions. Workers share tasks with the submitting thread. The single-camera profile uses four threads on CPUs 4–7, two capture buffers and full-resolution edge refinement. Decision thresholds and 3D acceptance rules are unchanged.

A single uncalibrated MJPEG preview can use the size negotiated by the camera. Set the actual resolution and frame rate before calibration. The Brio 101 delivered 1280×720 at 30 Hz. Use the 1280×800 preset only with a camera advertising that mode. A calibrated size mismatch fails closed.

On the physical plain Pi 5, the calibrated Brio saw IDs 16, 17 and 18 on a laptop display in all 360 measured frames. Capture averaged 29.99 FPS with zero reported drops. Median and p95 detector plus localization time were 7.05 and 24.32 ms. An installed dashboard window of 300 frames gave 7.17 and 26.91 ms. These exclude USB capture and screen display delay. The displayed tags have no surveyed distances, so this only checks pose availability. NetworkTables was disabled in the live bench test.

On 200 iterations replaying 72 sampled grayscale frames, stock three-thread runs measured 9.77 and 9.57 ms median. Optimized four-thread runs measured 8.38 and 6.97 ms. Results matched across both detectors. The first optimized replay had a 15.43 ms p95 versus 10.37 ms stock. The second had 7.32 ms versus 10.55 ms. Tail latency varies with load. Repeat with field lighting and robot motion.

Run `/opt/vision/bin/vision -m scripts.benchmark_rk3588 --threads 4 --results /tmp/tags.json` for the synthetic 1280×800 test. Compare results at equal thread counts on the same board. The test includes blank, one-tag, three-tag, noisy and six-tag images. Keep other workloads constant.

## What is shared with the Jetson

The image packages the same Custom Vision application and dashboard. The
`orange_pi_5_tags` profile accepts CPU AprilTags only. Its native ARM64
detector, grayscale MJPEG input, 3D pose solver, multitag localization and
Java `camera_v1` output work without CUDA or TensorRT. The single-camera
and four-camera templates both start without calibration. Use a measured
camera calibration for 3D and add the measured mount and tag layout for
robot field pose. Keep the Jetson object profile and engine on the Jetson.

A GitHub push does not change a flashed card. The service loads the installed
files in `/home/vision/Custom-Vision` and `config/local.yaml`. The image
also includes a board-specific Python runtime and native module. Preserve
the board's configuration and calibration with `./deploy/orangepi/manage.sh pull`
before replacing anything. Keep an existing working card as a fallback.
An updated dashboard requires installing the matching app files or using a
fresh image. The Brio configuration in the build stage is a test input only.
The flash image contains the Pi profiles.

## First boot

1. From Custom-Vision on this Mac, run `./deploy/orangepi/manage.sh verify`. The helper verifies the compressed image against the adjacent SHA-256 file and compares the paired public key with this build. Preserve the laptop key at `~/.ssh/1086_orangepi5`. Only the public key was placed in the image. The dedicated local private key has no passphrase. Keep it private and keep the image specific to this setup.
2. Use an image writer supporting raw `.img.xz` and verification. Check the destination carefully. Select a spare microSD for this Pi. Writing replaces its contents. Do not copy the compressed file into a mounted filesystem.
3. Insert the card with power off, connect the USB tag camera and Ethernet to a trusted DHCP network shared with the laptop, then power the Pi. Give it time to generate SSH host keys and start services. No monitor, interactive installer or manual package setup is intended.
4. Double-click [Open Orange Pi.command](Open%20Orange%20Pi.command) on the Mac. Confirm the SSH host identity on first use. The helper opens the dashboard after the SSH tunnel answers. Keep the terminal open. Close with Control-C. If name discovery fails, use the DHCP lease IP via `VISION_HOST=192.168.1.50 ./deploy/orangepi/manage.sh dashboard`, substituting the actual address. Open [localhost port 5801](http://127.0.0.1:5801). Set `VISION_LOCAL_PORT` if needed.
5. Double-click [Pull Orange Pi Logs.command](Pull%20Orange%20Pi%20Logs.command) to make a new local snapshot under `data/orangepi`. It includes config, calibration, data, package versions and recent service logs. It leaves the originals on the board.

```sh
./deploy/orangepi/manage.sh status
./deploy/orangepi/manage.sh cameras
./deploy/orangepi/manage.sh java
./deploy/orangepi/manage.sh ssh
./deploy/orangepi/manage.sh restart
./deploy/orangepi/manage.sh pull
```

The user is `vision@tags1086.local`. Login is by operator key only. SSH allows local forwarding to the vision dashboard. The service runs as `vision` with camera access and a restricted filesystem. It starts on boot and restarts after process failures. A missing camera can produce a disconnected status even when the service is healthy.

## Camera and pose

The image runtime enables the localhost dashboard and team 1086 NT4 under `/CustomVision/home-orange-pi-tags`. The source template disables them for development. `config/local.yaml` on the board is the active copy. Its factory mode requests 1280 × 800 MJPG at 60 FPS, grayscale decoding, CPU native tag36h11, three threads, 2× detection decimation, edge refinement and joint pose solving. The actual camera must advertise the selected tuple. Select a supported mode in the [existing browser controls](../../docs/dashboard.md). Calibration, field upload, POI and diagnostics remain available. No calibrated robot pose is assumed on first boot.

- Measure the actual lens at the chosen resolution. Follow [camera calibration](../../docs/apriltags.md). Measure translation and orientation of this tag camera independently from the Jetson stereo camera.
- Print [practice tags](../../output/pdf/practice-tags.pdf) at actual size on US Letter. Measure the outer black square. The current configuration expects 165.1 mm. Keep the white margin. Mount ID 101 and optionally ID 102 flat and upright. Measure tag centers from the taped floor origin. Tag +X is its outward normal. A tag on the far X wall facing the start has yaw 180°.
- Generate a separate local WPILib layout on the Mac. Replace the example numbers with your survey and upload the JSON in the dashboard. The 4 × 3 m example is for calibration. It does not define a driving lane.

```sh
.venv/bin/python -m custom_vision.home_layout --length 4 --width 3 \
  --tag 101 4 2 .9 180 --tag 102 4 1 .9 180 --output data/home-measured.json
```

Measure timestamp correction and its uncertainty with the camera operating. Do not set verification merely to get a pose. Check yaw, scale and position on independent taped poses. On the Pi run `/opt/vision/bin/vision -m custom_vision.practice config/local.yaml`. Only a complete live calibration, mount, layout and verified timing produce `tagRevision`. Use that exact number in the measured practice file. Omit it to remain tagless. The roboRIO checks the compact `front_tags/practice_pose_v1` correction at capture time against recent odometry. Single tags receive negligible heading weight.

## Add cameras and connect to Java

The factory image starts with one camera. For two to four, keep a separate copy of the working `config/local.yaml`. The image also includes `config/four-camera-template.yaml` from [this source](../../config/orange-pi-four.yaml). Set unused entries to `enabled: false`, give each lens a distinct stable device path and supply each calibration and measured robot transform. All cameras must share one surveyed field layout and robot origin. Check USB topology with `lsusb -t`, exposure, power, bandwidth and frame loss as each camera is added. There is no requirement that the tag cameras be synchronized pairs.

The template has publishing and dashboard disabled. Preserve the factory loopback dashboard address and enable the services you need in the active local copy. Keep `networktables.java_stream` enabled for the [season Java API](../../../Custom-Vision-Java/docs/SEASON.md). Check the candidate with `/opt/vision/bin/vision -m custom_vision.app --config config/four-camera-template.yaml --check` before making it active. After restarting the service, run `./deploy/orangepi/manage.sh java` on the paired laptop. For an entire file, use `./deploy/orangepi/manage.sh java-class > TagCameras.java` with a fresh destination. Copy that file to `src/main/java/frc/robot/`. Uncalibrated inputs get observation-only declarations. Copy the generated rig fields into the robot project or the generated practice properties into a measured practice setup. Choose either the rig or the previous single-camera `tagRevision` correction for a given run. Do not feed the same exposure twice.

The four-camera starting preset uses 800 × 600 grayscale MJPEG, one native thread per camera, 1.5× decimation, contrast threshold 24 and a 5 ms NT send period. These are starting values from [synthetic tests](../../../Custom-Vision-Java/docs/SEASON.md#measurements). The program groups tag frames within 3 ms. When the cameras drift apart or a worker drops out, it uses immediate flushes until it observes a complete near-simultaneous group again. Periodic delivery remains active throughout. A blank image, loss of the USB device and a rejected pose are different states.

## Profile before tuning

For an isolated real camera measurement, stop the service from the laptop, connect via the helper's ssh subcommand, run the following on the Pi, then start the service from the laptop again. Choose a new report name on each run.

```sh
cd ~/Custom-Vision
/opt/vision/bin/vision -m custom_vision.profile_camera \
  --config config/local.yaml --frames 600 --report data/native-01.json
```

Compare detection rate, false IDs, surveyed pose error, ambiguity, p95 and p99 latency, drops, delivered FPS and peak memory at equal lighting and motion. Test native and Pupil with two and three threads, 1.5× and 2× decimation and preview on/off. Keep the lowest-latency configuration that maintains the required distance and localization quality. The image uses single-threaded BLAS and OpenMP defaults, lean CPU dependencies and 640 px, 8 FPS preview when requested.

## Build and evidence

Run `./deploy/orangepi/build.sh` from Custom-Vision with Docker available. The recipe pins a signed Armbian 26.11.3 Trixie vendor 6.1.172 base and checks its digest and signing fingerprint. It stages only selected source and CPU packages. The overlay provisions an operator key and first-boot host key generation, enlarges the ext4 partition and preserves the Rockchip boot region. No block device is selected by the build. Set `VISION_IDENTITY` to a dedicated Ed25519 key pair before rebuilding to change the operator.

Use the adjacent `.sha256` file and `./deploy/orangepi/manage.sh verify` for the current paired image. A rebuild can yield a different digest. The build checked GPT, ext4, loader bytes, installed hashes, SSH authentication in a disposable copy, a local dashboard session and NT loopback. The latest ARM64 container check had 263 passes and 29 skips.
The image readback also checks a synthetic calibrated three-tag CPU pose
without writing any camera calibration or robot mount into the image.
In an earlier run on the Mac's ARM64 container a three-tag rendered scene passed 240/240 frames per backend, with two-thread p95 compute times of 1.61/1.76 ms native and 1.49/1.58 ms Pupil. These runs omit camera, USB, display and network costs. The physical measurements above used the existing card with the updated app. A fresh flash of the generated card and multi-camera thermal endurance still need hardware tests.
