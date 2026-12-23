# 1086 home robot setup

Use the `main` branch in the six companion repositories. Clone them into one parent directory with their original names.

```bash
for project in Custom-Vision Custom-Vision-Java FRC-World-State 1086-On-The-Fly-A-Star FRC-Swerve-Kitbot FRC-World-Model
do
    git clone --branch main "https://github.com/Antigro09/$project.git"
done
```

Keep full Git history. The kitbot builds from reviewed revisions in the planner and World-State checkouts. No team Rebuilt checkout is needed for this workflow.

For the actual robot, start with the [OAK-D S2 fixed-focus check](OAK-D-S2.md). The S2 computes registered depth. V8 uses its RGB output. The Orange Pi 5 remains the tag processor.

For the two-webcam bench, start **Custom Vision • Two cameras** on the Jetson.
See the [setup guide](../deploy/jetson/README.md#two-independent-usb-cameras)
and [bench results](FUEL-BENCH.md). The Brio and C310 operate independently.
The two views are unsuitable for stereo ranging. Keep motion disabled.

## How a frame becomes a plan

```mermaid
flowchart TD
    B[Brio bench camera] --> C[One decoded image and timestamp]
    C --> A[AprilTag IDs and pixel corners]
    C --> Y[FUEL boxes and scores]
    A --> D[Local dashboard]
    Y --> D
    OP[Orange Pi cameras] --> T[Calibrated tag estimates]
    O[OAK-D S2 aligned RGB and depth] --> JT[Jetson V8]
    JT --> D
    JT --> G[Measured mount and timing]
    G --> F[Robot-relative targets and clearance]
    T --> J[CustomVision Java readers]
    F --> J
    J --> K[Kitbot observations and logs]
    K --> W[World-State tracks and selection]
    W --> P[Constrained A* routes]
    P --> V[Validation and Studio display]
    K --> M[Offline training and evaluation]
```

The single Brio demo ends at the dashboard. It shares each 720p frame between CPU AprilTags and GPU FUEL detection. Exposure applies to both tabs. NetworkTables is off. For stereo and multiple tag cameras, use measured calibration, camera poses and capture timing. The kitbot ships in `TRACK` mode with no drive actuation. Follow the commissioning checklist before considering any motion.

| Checkout | Start here |
| --- | --- |
| [Custom-Vision](../README.md) | [Jetson bench and stereo](../deploy/jetson/README.md), [Orange Pi](../deploy/orangepi/README.md), [FUEL data](FUEL.md) |
| [Custom-Vision-Java](https://github.com/Antigro09/Custom-Vision-Java/tree/main) | [Java camera API](https://github.com/Antigro09/Custom-Vision-Java/blob/main/docs/SEASON.md) and the offline WPILib dependency in `season/` |
| [FRC-World-State](https://github.com/Antigro09/FRC-World-State/tree/main) | Java tracking, selection, acceptance tests and adapters |
| [1086-On-The-Fly-A-Star](https://github.com/Antigro09/1086-On-The-Fly-A-Star/tree/main) | [A* Studio](https://github.com/Antigro09/1086-On-The-Fly-A-Star/blob/main/docs/Studio.md), constraints and replay |
| [FRC-Swerve-Kitbot](https://github.com/Antigro09/FRC-Swerve-Kitbot/tree/main) | [Commissioning](https://github.com/Antigro09/FRC-Swerve-Kitbot/blob/main/docs/COMMISSIONING.md) and the roboRIO 2 project |
| [FRC-World-Model](https://github.com/Antigro09/FRC-World-Model/tree/main) | [Training sessions, formats and splits](https://github.com/Antigro09/FRC-World-Model/blob/main/docs/KITBOT.md) |

## Try AprilTags with a laptop

Open [the offline test board](../tools/tag-board.html) from your local checkout in a browser. Press `0`, `1`, `3` or `6` to check acquisition and loss. Press `−` or `+` to resize. Read the [Brio bench results and limits](BRIO-BENCH.md) before using the numbers for robot decisions.

## First desktop checks

Use Java 17 with a populated 2026 WPILib and Gradle cache. Run these in the parent directory. These commands build and test locally.

```bash
(cd FRC-World-State && ./scripts/test.sh && ./scripts/test-vision-adapter.sh ../Custom-Vision-Java ../Custom-Vision)
(cd Custom-Vision-Java && ./gradlew --offline -p season check build)
(cd FRC-Swerve-Kitbot && ./scripts/stage-vision.sh && ./scripts/stage-shadow.sh && ./gradlew --offline test jar)
(cd 1086-On-The-Fly-A-Star && ./gradlew --offline -PkitbotStudio=../FRC-Swerve-Kitbot build studioJar)
```

Open Studio with `java -jar 1086-On-The-Fly-A-Star/build/libs/AStar-Studio.jar --port 8086` and visit [the editor](http://127.0.0.1:8086/studio). For vision, open [the dashboard](http://127.0.0.1:5801/) on the Jetson while its bench runtime is running.

Camera calibration, robot logs, model weights, local CUDA binaries and TensorRT engines stay outside Git. Keep the tested Jetson bundle or rebuild using the matching model export, JetPack and engine checks. A clean clone alone cannot supply a trained engine or physical calibration.
