# Team 1086 • Jetson SD v2 and Orange Pi SD v1

Both stations start Custom Vision automatically and look for the team 1086 NT4 server. Use Ethernet on the robot network. The Java camera stream is enabled. The camera does not command the drivetrain.

| Target | Download | Output | Default |
| --- | --- | --- | --- |
| Plain Orange Pi 5 | [Unpaired image](https://github.com/Antigro09/Custom-Vision/releases/download/vision-sd-v1/1086-tags-orangepi5-arm64.img.xz) | 2.70 GB | Native AprilTags, 1280×800 MJPEG, 60 Hz requested |
| Jetson Orin Nano developer kit with JetPack 6 firmware | [Image delta](https://github.com/Antigro09/Custom-Vision/releases/download/vision-sd-v2/1086-objects-orin-nano.img.delta) plus [NVIDIA base](https://developer.nvidia.com/downloads/embedded/L4T/r36_Release_v4.4/jp62-r1-orin-nano-sd-card-image.zip) | 24.09 GB | CUDA and TensorRT FUEL, 1280×720 MJPEG, 30 Hz requested |

## What changed on the Jetson

The public v2 image runs the released FUEL detector. It builds FP16 locally at TensorRT optimization level 2 and requests a guarded 1020 MHz GPU minimum while the camera app is active. It includes the updated decoder. The team's separate private V8 + motion card also carries the two-class weights and a read-only world model. Those weights are excluded from this download. [Performance and startup checks](../../docs/JETSON_GPU.md) cover the tested machine and differences.

## Make a flashable card

Download [prepare.py](https://github.com/Antigro09/Custom-Vision/releases/download/vision-sd-v2/prepare.py) to an empty directory on your laptop. Run the command for your board from that directory. Requires Python 3.9+, curl and OpenSSH. Allow 40 GB free for the Jetson. The tool checks SHA-256 and creates a regular file. It never selects a drive.

```sh
python3 prepare.py orangepi5
python3 prepare.py jetson
```

- Pi pairing uses the laptop's `~/.ssh/1086_orangepi5` key, generating a dedicated unencrypted pair if missing. Keep the private key secure. To use an existing identity, pass `--public-key path/to/your_ed25519.pub`. The unpaired image contains no operator login key. The preparation step makes the result unique to its owner.
- Jetson preparation downloads the original JetPack 6.2.1 ZIP directly from NVIDIA. Use `--base path/to/jp.zip` to reuse the exact ZIP. Only APP filesystem blocks change. The script verifies the final disk hash. The delta cannot boot by itself.
- Flash **the resulting .img** to a spare microSD with verification on. This erases the selected card. Keep your existing card and measured profiles. Use 64 GB or larger on the Jetson.

## First boot and dashboard

- **Pi** starts headlessly. Forward the dashboard with `ssh -i ~/.ssh/1086_orangepi5 -N -L 15805:127.0.0.1:5801 vision@tags1086.local`. Open [localhost port 15805](http://127.0.0.1:15805). Use the actual camera mode before calibrating.
- **Jetson** requires [NVIDIA setup](https://docs.nvidia.com/jetson/archives/r36.4.4/DeveloperGuide/SD/FlashingSupport.html#headless-mode-flow-in-oem-config) once, by USB serial without a monitor or using a display. Create your own user and expand APP. No SSH password is bundled. For console-only operation after setup run `sudo systemctl set-default multi-user.target`. The initial engine build takes time. Follow `sudo journalctl -fu custom-vision`. Forward with `ssh -N -L 15801:127.0.0.1:5801 YOUR_USER@YOUR_HOST.local`. Open [localhost port 15801](http://127.0.0.1:15801).
- The two NT roots are `/CustomVision/home-orange-pi-tags/front_tags` and `/CustomVision/jetson-objects/intake_objects`. Existing consumers use those names. Check `camera_v1`, `result`, `time_sync_valid`, increasing frame IDs and freshness on the actual controller. Test camera removal, recovery and power cycling with the drivetrain disabled.

## Before a match

The Pi app ran on a physical board with a calibrated Brio. The image readback tests verified CPU 3D MultiTag and Java packet publication. The Jetson ARM64 readback tested native imports and NT4 loopback. Neither newly written card has completed a physical boot test. A 30 Hz bench run does not establish field localization accuracy.

Measure each camera's intrinsics, mount and tag size, install the correct field layout and test against surveyed poses. The public Pi image contains no personal calibration. The Jetson's default single-camera model reports pixels. Metric pickup requires the matched stereo inputs, stereo calibration and robot transform. Verify GPU inference, power, cooling, exposure, time sync and radio recovery under match conditions before enabling autonomous motion.

[Pi setup](https://github.com/Antigro09/Custom-Vision/tree/vision-sd-v1/deploy/orangepi) · [Jetson setup](https://github.com/Antigro09/Custom-Vision/tree/vision-sd-v2/deploy/jetson/sd) · [Java API](https://github.com/Antigro09/Custom-Vision-Java) · [Source and training steps](https://github.com/Antigro09/Custom-Vision/blob/vision-sd-v1/docs/FUEL.md)

The FUEL model uses [Ultralytics YOLO26](https://huggingface.co/Ultralytics/YOLO26) and [Project516 REBUILT FUEL](https://huggingface.co/datasets/project516/rebuilt-fuel-dataset) under [AGPL-3.0](https://www.gnu.org/licenses/agpl-3.0.html). The model export and validation examples retain provenance in `/opt/vision/PUBLIC-SOURCES.json`. NVIDIA components come directly from NVIDIA. The Pi uses [Armbian](https://www.armbian.com/orangepi-5/) and [AprilTag 3.4.5](https://github.com/AprilRobotics/apriltag/tree/94be783968e5091bcc9972c72c84fd63efce2935).

## USB recovery

See [USB recovery and firmware checks](USB.md) to build independent recovery media from these prepared images.
