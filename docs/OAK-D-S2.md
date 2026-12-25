# OAK-D S2 fixed focus on the 1086 kitbot

**First connection.** With the robot disabled, connect one fixed-focus S2 directly to a SuperSpeed port on the Jetson with a USB 3 data cable. The [V8 profile](../config/v8-oak-d-s2.yaml) retries while the camera is absent. Open [vision on the Jetson](http://127.0.0.1:5801/). From a laptop run `ssh -N -L 15801:127.0.0.1:5801 -L 15802:127.0.0.1:5802 USER@JETSON` with the actual login and address, then open [vision](http://127.0.0.1:15801/) and [motion](http://127.0.0.1:15802/).

The first check is simple. Aim at a single FUEL ball. Look for a blue box and a surface depth labeled **Z**. Move closer, then farther away. A green group shows estimated membership. There may be background between the balls, so the group has no single depth. A clipped box, a patch with mixed depths or too many missing pixels can still have a box without Z.

The configured service is headless and uses team 1086 NetworkTables when reachable. On the bench the world model stays in shadow mode. No robot control changes are required to open either page.

## What runs where

```mermaid
flowchart LR
  subgraph S2["OAK-D S2 fixed focus"]
    A["Color camera A"] --> C["Undistorted RGB view"]
    B["Mono B and C"] --> S["StereoDepth on RVC2"]
    C --> S
    S --> Z["Depth aligned to RGB in millimeters"]
    C --> P["Synchronized pair"]
    Z --> P
  end
  subgraph J["Jetson"]
    P --> V["Verify times, projection and image sizes"]
    V --> D["V8 TensorRT · FUEL and robots"]
    V --> R["Sample measured surface Z"]
    D --> R
    R --> UI["Camera overlay and diagnostics"]
    R --> M["Measured RGB mount and timing"]
    V --> W["Obstacle regions from depth"]
    M --> N["Robot observations"]
    W --> N
    N --> F["Shadow forecasts with drive history"]
  end
  N --> K["roboRIO 2 readers and logs"]
  T["Orange Pi 5 AprilTags"] --> K
```

- [Luxonis lists](https://docs.luxonis.com/hardware/products/oak-d-s2) an IMX378 rolling-shutter color camera and two OV9282 global-shutter mono cameras on the fixed-focus model. The profile checks the device identity, RVC2, sensors, lens type and USB link. No autofocus commands are sent.
- The [RVC2 alignment path](https://docs.luxonis.com/software-v3/depthai/examples/image_align/depth_align/) uses the color output as the reference for StereoDepth. The S2 handles rectification, stereo matching, alignment and pairing. Only 1280 × 720 NV12 color and registered RAW16 Z are requested over USB at 30 FPS. The mono inputs are 640 × 400. Left-right checking and extended disparity run on the S2. The Jetson never runs a second disparity solver for this profile.
- The receiver keeps the latest pair. It checks both transformations, the actual RGB projection, skew (8 ms maximum), age (100 ms including processing) and monotonic timestamps. The camera-only profile reports in-range coverage from a subsample of the 0.25–6 m window. That window is a software filter. Establish the usable range on hardware.
- CUDA preprocessing and the shared V8 engine use the color image. The model sees the same two classes as before. The dashboard can switch RGB auto exposure on or save manual exposure and ISO. Applying settings restarts the stream. Recheck timing after any exposure change.
- The [USB deployment guide](https://docs.luxonis.com/hardware/platform/deploy/usb-deployment-guide) describes the Luxonis USB device. This deployment limits the rule to group `video`. Check `lsusb -t` and `journalctl -u custom-vision -n 40` if it never connects. The profile refuses USB 2 and does not switch to an unrelated webcam.

## Measure before using robot coordinates

1. Put a large, textured, flat target perpendicular to the color camera. Measure from the RGB optical center along its axis to the target surface. Place the target at 1.5 m for the example below, or change the argument. Keep the robot disabled.
2. On the installed Jetson run the following from the service account. The helper temporarily gives the check exclusive use of the camera and restarts the same vision service on exit. It never writes to the camera, saves images or publishes observations.

```bash
cd ~/Documents/Custom-Vision-v8-oak-s2
./deploy/jetson/check-oak-s2.sh --frames 150 --reference-z-m 1.5 \
    --export calibration/oak-s2.json
```

3. The report gives host FPS, RGB sequence gaps, median and p95 skew, source age, usable coverage and center-depth error. It requires a stable projection and valid center samples in at least 90% of frames. The optional `--tolerance-m` rejects a run if its p95 absolute center error exceeds your stated tolerance. The export is only the effective color projection with a device digest. It never replaces an existing file or turns on robot coordinates.
4. Repeat without `--export` at several known distances. Check registration at the left, center and right using a target in front of a distant background. Include edges, low light, rolling FUEL, fast pans, blocked lenses and a USB reconnection. Measure again with the real dashboard, tags, drive data and radio active. Verify the invalid state on each dropout. Measure capture timing independently with a timestamped visual event. An 8 ms pairing limit does not prove clock accuracy.
5. Measure from the robot origin to the RGB lens, with +X forward, +Y left, +Z up. Record roll, pitch and yaw in degrees. Positive pitch tilts the camera down. Use the report's `rgb_half_angles_deg.down` for the actual crop. The front face of the upper 2 × 1 tube sits **10 inches behind the robot front** and its top surface sits **15 inches above the top of the front rail**. If the RGB optical center is E inches forward of that face and Z inches above that top, use D = 10 − E and H = 15 + Z. The [adjustable mount guide and CAD prompt](OAK-MOUNT.md) show how to calculate the tilt for the actual lens position and crop. Test floor visibility and valid depth beyond the bumper separately.

### Metric setup

Keep the shipped configuration in camera-only mode until those measurements exist. Use a private copy in `config/oak-local.yaml` for commissioning. All file paths in the YAML are relative to its directory. A changed device identity or projection invalidates the binding.

| Where | Inputs and units |
| --- | --- |
| `pipelines[0].calibration` | `../calibration/oak-s2.json` from the actual camera |
| `robot_to_camera` | `translation_m` and `rotation_rpy_deg` from the survey |
| `geometry` | `anchor: bbox_center`, measured `target_height_m`, verified range and uncertainty limits |
| `camera.oak` | Fit `depth_floor_std_m` and `depth_std_per_m2` from repeated references. Measure the surface-to-center correction `surface_offset_m` and set `height_tolerance_m` from independent errors. |
| `pickup` | `mode: metric`, `depth_backend: depthai`, `label: fuel`, validated `minimum_coverage`, `stop_x_m`, `half_width_m` and `obstacle_height_m` |
| `camera` | Keep `capture_correction_verified: false` until tested. Supply measured `capture_correction_uncertainty_ms` when verifying. |

Camera `surface_xyz_m` means right, down and forward in meters. The receiver projects pixel (u, v) at depth Z to ((u−cx)Z/fx, (v−cy)Z/fy, Z). Metric mode corrects a ball surface along that ray, applies the measured mount and checks center height and covariance. It ranges individual balls even when the dashboard groups their boxes. Raised depth regions can block a corridor without a robot classification. Only an unambiguous current robot match can feed a face to the traffic tracker. A lost view never proves the path is clear.

Test the private copy with `--no-nt` before replacing any service configuration. Use the [Java driver](https://github.com/Antigro09/Custom-Vision-Java/blob/main/docs/SEASON.md#reading-oak-d-s2-depth) version `0.3.0-local.3` or newer. The [protocol](../protocol/FIELDS.md) carries `oak_aligned_depth` without host disparity. Verify the new practice binding with `python -m custom_vision.practice config/oak-local.yaml` under the service environment. Keep the robot passive through that check.

## Reinstall or roll back on the private Jetson

The existing V8 tree, local V8 engine, NVIDIA Python environment, GPU startup wrapper and systemd service must already be present. The public SD image alone does not supply the private engine. Leave the original tree intact. To stage a fresh sibling from a reviewed checkout, run these commands from its root on the Jetson.

```bash
set -euo pipefail
dst="$HOME/Documents/Custom-Vision-v8-oak-s2"
test ! -e "$dst"
cp -a "$HOME/Documents/Custom-Vision-v8" "$dst"
git archive HEAD custom_vision config/v8-oak-d-s2.yaml deploy/jetson scripts | tar -xf - -C "$dst"
cd "$dst"
py="$HOME/Documents/Custom-Vision/.venv/bin/python"
"$py" -m pip install --only-binary=:all: --no-deps --target vendor-oak depthai==3.13.0
./deploy/jetson/activate-oak-s2.sh check
./deploy/jetson/activate-oak-s2.sh activate
systemctl is-enabled custom-vision world-model
systemctl is-active custom-vision world-model
```

The drop-in changes the vision working directory and start command. It inherits the GPU and CPU setup. The DepthAI wheel stays under `vendor-oak`. On a fresh install also use the [matching world-model reader and schema](https://github.com/Antigro09/FRC-World-Model/blob/main/docs/JETSON.md#oak-d-s2-fixed-focus). To return to the previous webcam service, run `./deploy/jetson/activate-oak-s2.sh rollback` from the sibling. The updated reader still accepts old stereo and plane data.

## What we checked

| Run | Observed result | Limit |
| --- | --- | --- |
| Color USB webcam at 1280 × 720 | V8 detected isolated FUEL and grouped a pile. In two ten-second windows, disabling variable frame rate changed processing from about 20 to 33 FPS. The faster window had p50/p95 post-decode times of 4.68/5.68 ms. | Different camera, no depth. The 18 FPS preview was throttled separately. Counts are estimates. |
| Jetson V8 and DepthAI 3.13.0 replay | 32 private images × 5 repeats. All 160 box, class, group and score comparisons matched with and without simulated 1.5 m depth. Received message to result took 6.20/7.64 ms p50/p95. A repeat while the webcam was running took 7.13/10.12 ms. | Same decoded pixels. Excludes the real S2, exposure, device processing, USB transfer, radio and physical accuracy. |
| Synthetic geometry and receiver | A FUEL center at (2, 0.2, 0.075) m and a robot face at (2, −0.5) m survived the handoff. At the fixture pose (1, 2, 0), that face reached (3, 1.5) m on the field. The sparse corridor stayed unknown. | The previous receiver rejected the new method. The updated receiver passed on the Mac and Jetson without live NT or drive commands. |

To repeat the contract test run `PYTHONPATH=.:../FRC-World-Model .venv/bin/python -m scripts.check_oak_bridge` from Custom-Vision. The V8 replay uses `python -m scripts.replay_oak_s2 build/oak/nv12 --prepare data` with the private replay set and a new output directory. Transfer only those temporary NV12 inputs to the same path on the Jetson and run `python -m scripts.replay_oak_s2 build/oak/nv12` with the Jetson interpreter and vendor paths above. Delete the temporary copies afterward. No weights, calibration files, credentials or home footage belong in Git.
