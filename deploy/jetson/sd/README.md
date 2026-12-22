# Jetson Orin Nano developer kit SD card

This is a Team 1086 vision image for the SD-boot Orin Nano developer kit with compatible JetPack 6 firmware. Its base is NVIDIA's [JetPack 6.2.1 image](https://developer.nvidia.com/downloads/embedded/L4T/r36_Release_v4.4/jp62-r1-orin-nano-sd-card-image.zip), L4T 36.4.4. Use a spare 64 GB or larger microSD card. Preserve the original card and back up camera profiles separately. The public v2 release distributes our changes as a [delta](../../images/README.md). Download the NVIDIA base from NVIDIA. Keep assembled disks, personal settings and private weights local.

## First boot

1. Verify the adjacent checksum with `shasum -a 256 -c 1086-objects-orin-nano.img.sha256`. Write the raw image to the spare card with verification enabled. Flashing overwrites the selected drive.
2. Attach the object camera and Ethernet. Complete [NVIDIA's first-boot setup](https://docs.nvidia.com/jetson/archives/r36.4.4/DeveloperGuide/SD/FlashingSupport.html#headless-mode-flow-in-oem-config) once with a monitor or USB serial console. Select the maximum APP partition size. Create your own account and note the hostname. No user's password, Wi-Fi, SSH credentials or webcam calibration is installed.
3. On normal boot, systemd runs `custom-vision.service` as the dedicated `cv1086` user. It builds a local FP16 TensorRT engine from the checked ONNX export. Keep power connected. The dashboard appears after the engine builds. Inspect progress with `sudo journalctl -fu custom-vision`. A failed engine build leaves an error in the journal. There is no fallback to an untrained detector.
4. On the Mac, substitute the login and hostname you selected in `ssh -N -L 15801:127.0.0.1:5801 YOUR_USER@YOUR_HOST.local`. Open [the dashboard](http://127.0.0.1:15801). The default is one 1280×720 MJPEG camera, 30 FPS requested, grouped yellow FUEL detection, automatic NT4 connection to team 1086 under `/CustomVision/jetson-objects`. Select `fuel-trt.yaml` for an offline bench profile. Frame rate depends on the camera, light and hardware.
5. Verify the actual camera mode, FPS, exposure, cluster boxes, false positives and latency on the board. Run a sustained thermal test before robot use. A single color camera supplies pixel detections. Stereo depth needs a separately calibrated pair and the measured mount.

## Configuration

Edit `/var/lib/custom-vision/config/local.yaml` with the service stopped. The public model path is `/var/lib/custom-vision/best.engine`. The private Kitbot card uses `/var/lib/custom-vision/v8-fp16.engine`. Changing a managed model or builder input triggers a local rebuild. Other engine paths are operator-managed. Back up the active config before switching profiles. Example for a single 1280×800 monochrome tag camera.

```bash
sudo systemctl stop custom-vision
sudo cp -a /var/lib/custom-vision/config/local.yaml /var/lib/custom-vision/config/previous.yaml
sudo install -o cv1086 -g cv1086 -m 600 /opt/vision/config/mono-800.yaml /var/lib/custom-vision/config/local.yaml
sudo systemctl start custom-vision
```

Available SD profiles under `/opt/vision/config` include `factory.yaml` for objects, `mono-720.yaml` and `mono-800.yaml` for tags, and `color-720.yaml` and `color-800.yaml` for shared color input. Alternate profiles start with NT disabled. Tag profiles start in 2D. Calibrate before using 3D and measure the mount and layout for field pose. The normal two-board arrangement keeps tags on the Orange Pi. Keep the model and native libraries under `/opt/vision` read-only.

## Rebuild

From the repository root, run `VISION_PYTHON="$PWD/.venv-export/bin/python" bash deploy/jetson/sd/build.sh` on an ARM64 Docker host with Python, pip, shasum and curl. Provide the same private evaluated export and public validation partition required by [the package builder](../package.py). Allow about 100 GB of temporary space, including Docker storage. The script creates a new directory under `build`. It never opens a block device.

The build verifies pinned inputs, compiles CUDA for SM 8.7, CPU postprocessing, MJPEG and optimized Pupil against the extracted JetPack userspace, writes the app to APP, and compares all remaining bytes to NVIDIA's disk. It checks both GPTs, ext4, installed hashes, service links, native imports, NT availability and synthetic tag detection on image readback. These checks do not execute the GPU, OEM setup, camera capture or a physical boot.


## Private Kitbot card

Use this variant for the private shared V8 detector and the simulation-trained motion model. Start with an empty staging directory containing the prepared public v2 disk. Place a verified V8 export at `models/bench-v8/v8.onnx` with its matching JSON sidecar. Prepare the [private motion runtime](https://github.com/Antigro09/FRC-World-Model/blob/main/docs/JETSON.md#build-a-private-runtime) for `cv1086`. With the repository import environment and e2fsprogs (`debugfs` and `e2fsck`) on PATH, allow another 50 GB free and run from the Custom Vision root

```sh
.venv/bin/python -m deploy.jetson.sd.private_image /path/to/1086-objects-orin-nano.img ../FRC-World-Model/build/private-root
```

The command checks the base hash and runtime, writes a separate `1086-objects-orin-nano-v8-shadow.img` plus checksum in the same directory, and reads the changed files back. It refuses an existing output. Keep both private files out of Git and release uploads. Verify the private file with `shasum -a 256 -c 1086-objects-orin-nano-v8-shadow.img.sha256` in that directory.

The same one-time NVIDIA setup applies. Both services then start unattended. Check [camera and clock status](../../../docs/JETSON_GPU.md) and the [two motion predictions](https://github.com/Antigro09/FRC-World-Model/blob/main/docs/JETSON.md). The Kitbot profile defaults to team 1086 observations and the Java camera stream, with pickup output off. Leave the robot in TRACK for first checks. Only valid drive history can populate the motion display. A single camera cannot supply the required stereo range.

We rebooted the existing Jetson installation and exercised its GPU and camera. The new disk files have offline filesystem and readback checks. A fresh-card boot, OEM setup, reboot and measured stereo test on the robot are still needed. For a separately prepared boot disk see [private USB recovery](../../images/USB.md#private-kitbot-usb).
