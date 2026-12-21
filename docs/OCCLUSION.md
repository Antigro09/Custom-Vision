# V8 · Can we still see a robot when something gets in front of it?

**Keep this as a bench candidate.** We got a small gain under a synthetic obstruction and heavy blur. Regular onboard recall was flat and the longer match replay got worse. Don’t swap the installed model based on the good clip. [Open the aggregate results](benchmarks/joint-v8.json) or compare frames locally.

## What changed

We kept one 512 × 512 forward pass for FUEL and robots. We fitted a 64-unit robot classifier with 1,140 updates per scale, seed 8186 and added 2,296 augmented views to the 13,515 earlier ones. That’s 15,811 training views counting augmentation. The 287 source images for this augmentation include 218 already reviewed in previous rounds and 69 newly labeled images with 64 robot boxes.

- 30 new images came from [robot-mounted cameras](https://huggingface.co/datasets/wt200999/apriltag-dataset/tree/527979f5ee524ea769cf1d15a948fa19d389129c), including WPI, THOR East, Daly and Newton. We used our robot annotations. The archive has AprilTag labels. These are sampled images.
- 39 came from hallway shooting and shooting on the move in [Team 5531’s practice recordings](https://github.com/jranderson6364/frc-2026-portfolio/tree/68b456da7f1487d903375fb826199332e19f4bd9/media). We held back the fast turn and Troy practice field videos. These are external views of the same team’s hardware.
- A foreground strip covers part of a robot. The label gets clipped to the visible portion. We also vary scale, orientation and directional blur. A strip can’t reproduce a moving intake or a real second robot. New views were used for per-image classification. The temporal code runs after inference.
- We chose settings on older onboard frames excluding Q67, WPI 360°, practice frames and blurred copies. The new logits contribute 12.5% on stride 8 and 15% on stride 16. The largest grid stride retains V7’s classifier. Bias changes in stride order are −0.02, 0 and −0.04. The model combines these weights at export. We preserved geometry, the FUEL channel, the score guard at 0.25 and V7’s tracking rules. The frozen model hash starts with `e5ee67549d20`.

## Same frames, same matching

Each cell shows **correct matches / extra boxes**. A prediction has to overlap a labeled robot by at least 50% IoU. Standard decoding uses confidence 0.25 and NMS 0.45. Tracked rows use the same optional V7 tracker with limited weak recovery on all three models.

| Panel | Labeled appearances | V5 | V7 | V8 |
| --- | ---: | ---: | ---: | ---: |
| Historical onboard, standard | 502 | 225 / 68 | 233 / 71 | 233 / 72 |
| Same images, 3 px horizontal blur | 502 | 178 / 59 | 190 / 71 | 189 / 71 |
| Same images, 7 px horizontal blur | 502 | 80 / 24 | 93 / 43 | 96 / 41 |
| Bare chassis, standard | 21 | 0 / 25 | 7 / 22 | 6 / 21 |
| Q67, 14 clips, tracked | 48 | 26 / 8 | 27 / 7 | 27 / 6 |
| Same clips with synthetic obstruction, tracked | 48 | 19 / 9 | 19 / 9 | 20 / 7 |
| Q67, 11 earlier clips, tracked | 96 | 67 / 15 | 66 / 23 | 64 / 26 |
| Practice turn, tracked | 111 | 99 / 0 | 111 / 0 | 111 / 0 |

Standard V8 precision and recall on the 521 historical onboard images were **76.39% and 46.41%**. V7 was 76.64% and 46.41%. Eight previously reserved snapshots yielded just one hit in seven appearances and one extra for each model. This is a major limitation on unfamiliar cameras.

The [9483 Q67 footage](https://github.com/Team-6907/u2024_game_piece_detection/blob/80bf9ca2a10d8334c4ec342422e3d8e8313871dc/video/input/FRC%209483%20Robot%20POV%20-%202024%20Milstein%20Q67.mp4) was also used to study V7. All Q67 sets share a match. The 14 clips include 126 scored frames with 78 empty frames. We covered the left 30% of the widest labeled robot, clipping all visible labels. Context and empty frames without boxes stay unchanged. This tests a known partial obstruction. It doesn’t establish performance through natural occlusion. V8 recovered the same ID after three gaps on this altered clip. On the unaltered version there was one ID change in 22 consecutive matched pairs.

The turn uses 111 successive portrait frames with four lead-in frames, one spinning robot and manually placed keyframes every five frames. Labels in between were interpolated. The same ID survived 110 consecutive pairs. These are repeated views, and this sample cannot establish multi-robot identity accuracy.

A second [Troy practice replay](benchmarks/v8-practice.json) follows one active low chassis through a pile of FUEL with the original presentation timestamps. We ran all 251 consecutive full frames and interpolated visible bounds between annotations every ten frames. V5 and V7 each matched 219 frames. V8 matched 217. V5 had zero ID changes in adjacent matches. V7 and V8 each had one. Decoded FUEL was identical. Several parked machines are visible off the practice area, so this target-only test has no precision score. The continuous match test still covers only one onboard camera. We need a new on-robot recording from a different mount.

## FUEL and runtime

On 1,053 color practice frames all three found 4,857 of 5,901 labeled balls with 273 extras. That gives **94.68% precision and 82.31% recall** before grouping. We checked identical raw FUEL and box channels plus decoded FUEL detections on 1,913 historical images, eight snapshots, 2,028 transformed images and 1,061 video frames including context and reused scenes. The desktop application matched all 1,913 images and all 1,061 video frames with grouping off and on. Video checks also compare track IDs and recovery flags.

V8 forward pass plus decoding took 27.0 ms median and 45.9 ms p95 on this Mac during concurrent work. V7 was 26.1 and 44.1 ms. That excludes capture, stereo, publication and path planning. TensorRT speed and precision on the Jetson are still unknown.

## Reproduce locally

Use the original private data, review indexes and feature caches. Git contains code and aggregate measurements. New training and replay destinations must be empty. To inspect an existing run just regenerate the viewer and open `data/joint-v8-replay/index.html`. Switch among the camera views and use the gain and loss filters. The initial example is a V8 gain on frame 3826. Playback is slowed for inspection.

```sh
PY=.venv-export/bin/python
$PY -m scripts.train_occlusion
$PY -m scripts.compare_occlusion replay stress confirm motion turn occluded challenge
$PY -m scripts.occlusion_runtime
MODEL=models/joint-bench/occlusion-v8/last.onnx
$PY -m scripts.check_joint_runtime data/joint-v8-replay "$MODEL" --version v8
$PY -m scripts.check_joint_runtime data/joint-v8-replay "$MODEL" --version v8 --group-fuel
.venv/bin/python -m scripts.traffic_clip
.venv/bin/python -m scripts.occlusion_report
.venv/bin/python -m scripts.occlusion_viewer
.venv/bin/python -m scripts.stage_v8 "$MODEL" models/bench-v8
PYTHONPATH=.:../FRC-World-Model .venv/bin/python -m scripts.check_traffic_bridge
```

The bridge checks a real practice detection with a **synthetic** disparity plane and timestamps. It traverses depth segmentation, one-to-one association, wire serialization, schema validation and capture-time pose projection. A separate runtime test joins detection and depth in headless mode with the independent stop guard still blocked.

## Next bench session

1. Transfer the private ONNX and its matching JSON to a new directory on the Jetson with the updated code. Run `python -m scripts.stage_v8 /path/to/v8.onnx models/v8-device-trial --tensorrt` on that Jetson. This builds a separate FP16 engine and a detector settings file. It doesn’t change the running service. Use its settings only in an isolated bench profile. Preserve existing camera controls, calibration and live configuration.
2. Replay the same frames with the staged engine. Check confidence drift, detector and end-to-end p95 latency, dropped frames, thermal throttling and power. Check grouping off and on. Keep the established detector available for rollback. AprilTag localization stays on the Orange Pi.
3. With [verified stereo and timing](FUEL.md), use metric pickup, `temporal_robots: true` and the shared labels in order. Reuse same-pair depth regions. Only a unique measured overlap from a current strong robot box can publish a face. Missing depth stays missing. Independent obstacle discs, blocked status, pickup targets and FUEL grouping keep their own meanings.
4. Enable the [world-model traffic comparison](../../FRC-World-Model/docs/TRAFFIC.md) on the independent read-only subscriber. Compare vetoes, ID switches, unexpected clearance and missed stops with time-aligned odometry. The roboRIO still owns the robot. No motor command comes from this comparison.
5. Record continuous synchronized left and right frames at full camera rate with source timestamps, pose history, real dropouts, mount ID, exposure and calibration revision. Get a high center mount, low bumper view and side view. Record complete runs with two robots passing in opposite directions, a robot crossing behind the intake, sudden stops, FUEL piles and an empty lane. Label persistent IDs, visible boxes and occlusion. Keep complete drives and at least one whole mount out of training. One forward stereo camera can’t see behind the robot.
