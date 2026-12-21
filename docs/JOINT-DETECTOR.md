# One Jetson detector for FUEL and robots

**Follow-up** · [Onboard V3 and V4 training and results](MOUNTED-DETECTOR.md). The tables below cover the original V1 and V2 experiments.

I want one pass through the network for a color frame. Both old models used class 0, so just combining their output lists was going to give us two inferences and two meanings for zero. I kept the robot checkpoint as the starting point, moved its class to 1 by name and trained the shared detector on both tasks.

**Desktop experiment only.** The current FUEL profile, competition images, Orange Pi and robot are unchanged. The candidate profile is [joint-preview.yaml](../config/joint-preview.yaml) with local dashboard only and NetworkTables disabled.

## What runs where

```text
Jetson
  left image  →  letterbox RGB 512 × 512  →  one YOLO26n
                                              ↓
                     [1, 6, 5376]  cx cy w h fuel_score robot_score
                                              ↓
                   best class per location → suppress duplicates per class
                                              ↓
                   ┌──────────────────────────┴────────────────────┐
               0 · FUEL                                       1 · robot
        individual box → range if valid                       pixel box only
        grouped 2D preview + singles                         dashboard + full JSON
        pickup stream + Java camera packet                    excluded from pickup
  right image → stereo correspondence for FUEL and a separate depth obstacle check
Orange Pi 5
  tag cameras → AprilTag localization → robot pose updates
```

The C++ decoder reads both scores straight out of one TensorRT buffer. It keeps overlapping boxes from different classes. Both native and NumPy paths suppress duplicates within each class. No fixed top-K cut. The 5,376 locations are the 64² + 32² + 16² output grid. One box can still miss an object, especially in a pile.

Only FUEL gets the yellow-shape check, grouping or optional crop refinement. The preview turns refinement off so it needs one inference. If enabled in pixel mode, the detector can spend an extra pass on a packed set of distant piles using the same engine. Ranging always uses individual detections. The dashboard and full JSON retain both classes. Pickup count, target flags, selected target, pickup_v1 and camera_v1 are FUEL-only so older Java code cannot fall back to the highest-confidence robot. A 2D robot box provides no measured distance or velocity. Depth-based obstacle checks stay independent.

## What went into training

The [robot-only pilot](ROBOT-PILOT.md) and [FUEL experiment](FUEL.md) are the controls. Both joint runs used the Mac GPU, 512 pixels, batches of 16, seed 1086 and the final epoch. The small built-in validation set has only FUEL, so its AP says nothing about detecting robots. The comparison below uses the exported raw heads from all three models.

| Pass | Training images | FUEL boxes | Robot boxes | Images with incomplete FUEL labels |
| --- | ---: | ---: | ---: | ---: |
| Joint 1, 12 epochs | 640 | 743 | 854 | 210 |
| Joint 2, 7 additional epochs | 1,495 | 1,447 | 3,320 | 853 |

The second pass reuses examples. Don't add the two counts. It starts from Joint 1, freezes the first four modules and reduces the starting learning rate from 0.001 to 0.00035. It brings back all 800 broadcast training frames, 200 other robot examples, 47 previously checked negatives, 44 real FUEL photos, 144 earlier synthetic examples, 111 new synthetic composites, 93 tall views, 42 additional negatives and 14 real mixed crops.

For robot-only labels, a zero in the FUEL channel of the loss mask means we don't know whether a ball was there. Both YOLO training heads ignore that class on those frames. Robot classification and box training still run. Cross-image augmentations are off because a per-image mask would be wrong across a mosaic. Synthetic composites use clean training cutouts on older training backgrounds and avoid labeled robots. They test appearance, with no physical scale or depth truth.

### New material

| Local folder under data/ | What it contains | Use |
| --- | --- | --- |
| tall-v2 | 91 unused [2024 NoteDetection](https://www.kaggle.com/datasets/nithilanr/2024-frc-notedetection-dataset) images and two [2019 Detroit](https://commons.wikimedia.org/wiki/File:FIRST_Championship_Detroit_2019_%E2%80%93_FRC_bot_3.jpg) photos. 93 manually boxed robots with apparent height at least 1.30 times width. 18 reach 2.0. | Train. Foreshortening and cropped views affect aspect ratio. |
| empty-v2 | 25 field or fixture views and 21 practice distractors. Includes Detroit, 2024 field walkthrough, [2025 MITVC](https://commons.wikimedia.org/wiki/File:FRC_field_2025MITVC.jpg) and three crops of [one Ontario REBUILT image](https://commons.wikimedia.org/wiki/File:2026_FRC_Field_ONCMP.jpeg). | 42 train, 4 held out. Orange game pieces are background. |
| mixed-train-v2 | 14 crops, 14 robots and 89 FUEL boxes from eight training events in [Team Paradox Parallax](https://huggingface.co/datasets/TeamParadox/parallax-det-v5). | Joint 2 only. Parent frame and crop stay together. |
| mixed-v2 | 7 real match crops with 7 robots and 54 FUEL boxes from the same archive. | Separate diagnostic from existing 2026casnd and 2026txama test parents. No new independent matches. |
| mounted-v2 | 38 color frames from [Team 9483, Milstein Q67](https://github.com/Team-6907/u2024_game_piece_detection/blob/80bf9ca2a10d8334c4ec342422e3d8e8313871dc/video/input/FRC%209483%20Robot%20POV%20-%202024%20Milstein%20Q67.mp4). Score strip removed. | Entire 163-second drive reserved for evaluation. |
| mounted-extra-v2 | 38 [monochrome POV frames](https://huggingface.co/datasets/wt200999/apriltag-dataset/tree/527979f5ee524ea769cf1d15a948fa19d389129c) from 4451 at Daly Q52, 5406 at Newton Q80 and Q108, 190 at WPI Q66. | Evaluation only. These are sparse 2025 frames. |

Each supplement has an explicit approved.json. Only listed images and normalized YOLO labels count. Keep the source notices, crop coordinates and hashes. New boxes were visually placed and checked by an AI assistant. They need a second human review for edge cases. Small, carried or partly hidden FUEL can be ambiguous. A visible ball is not necessarily reachable. A FUEL box cannot authorize a pickup by itself.

Training uses [Project516](https://huggingface.co/datasets/project516/rebuilt-fuel-dataset), Team Paradox annotations, and the earlier robot source mix under their respective terms. The 2019 Detroit images by Stilfehler and 2026 Ontario crops from Rebeltronic are [CC BY-SA 4.0](https://creativecommons.org/licenses/by-sa/4.0/). Ismart733's MITVC image is CC0. Upstream annotation or software licenses do not settle rights to all footage. Keep the data, labels, review files and weights private. No onboard frames from these sources entered training.

## How I tested

I alternated which model ran first on each frame. The two specialists ran serially on the same preprocessed tensor. All models used the full raw grid, the same 0.25 confidence cutoff, 0.45 within-class NMS and 0.50 one-to-one match IoU. Measurements cover ONNX Runtime CPU with four threads and NumPy decoding after warm-up. They exclude capture, preprocessing, grouping, stereo, publishing and the rest of the robot loop. The original robot pilot used a different inference path.

**I’d take Joint 2 to the bench. I wouldn't use its boxes to steer around robots yet.** I got the mixed FUEL count back up to 51 of 54 and recovered 107 of the 114 broadcast matches lost in the first pass. The biggest gap is still the moving camera. We found 34 of 60 robots in those views. The two-model reference found 40.

Each cell shows matches / labeled boxes, followed by unmatched predictions in parentheses. An inaccurate box can be both a miss and an extra. Labels are provisional. The two shared passes reuse evaluation data. Treat these as development comparisons because the first results informed the second training run.

| Diagnostic | Separate | Joint 1 | Joint 2 |
| --- | ---: | ---: | ---: |
| Practice FUEL, 9 frames | 22/23 (0) | 22/23 (0) | 23/23 (0) |
| FUEL in 7 mixed match crops | 51/54 (1) | 43/54 (0) | 51/54 (0) |
| Robots in the same crops | 7/7 (0) | 6/7 (0) | 7/7 (0) |
| Broadcast robots, 150 frames | 503/598 (129) | 389/598 (110) | 496/598 (125) |
| Earlier manual robot sample, 63 frames | 46/52 (13) | 43/52 (1) | 43/52 (6) |
| Color onboard robots, 38 frames | 24/31 (13) | 19/31 (9) | 21/31 (16) |
| Grayscale onboard robots, 38 frames | 16/29 (28) | 11/29 (5) | 13/29 (10) |
| Small synthetic FUEL, 12 frames | 241/312 (20) | 228/312 (17) | 236/312 (15) |
| Medium synthetic FUEL, 12 frames | 312/312 (0) | 312/312 (0) | 312/312 (1) |

- **Tall robots** use the original reporting threshold of height ≥ 1.35 × width. On broadcast footage, the specialists found 38/58, Joint 1 found 30/58 and Joint 2 found 34/58. Joint 2 matched 7/15 tall onboard boxes. It found all four onboard boxes covering at least 15% of the image. That sample is tiny and projected area cannot establish distance.
- **Empty views** had zero detections from any model on the four held-out field/practice negatives. On the 29 onboard frames with neither target, the specialists incorrectly reported a robot on 17 frames, Joint 1 on 2 and Joint 2 on 10. Across all 76 onboard frames, Joint 2 also produced eight false FUEL boxes on six frames. There was no real REBUILT FUEL in those drives.
- **Synthetic stress** used fresh layouts with two piles of 12 and two singles per frame, reusing validation textures. The 333 inputs include 24 synthetic images and seven crops of existing test images. Don't pool these as independent samples. Metrics use individual boxes before grouping. The compiled and Python decoders agreed on grouped class, count and box coordinates rounded to 0.01 pixels on 87 inputs from the two onboard sets, mixed crops and empty diagnostic.

| Mac CPU, final comparison | Median | p95 |
| --- | ---: | ---: |
| FUEL stage inside the sequential pair | 15.25 ms | 22.98 ms |
| Both specialists in sequence | 30.31 ms | 45.98 ms |
| Joint 2 | 15.10 ms | 23.16 ms |

The shared ONNX file is 9,687,723 bytes versus 19,373,863 combined. File size does not measure peak RAM. Median compute time roughly halved against the sequential pair. The observed difference from FUEL alone is small enough to treat as noise. Those numbers cannot establish Jetson FPS.

The final local checkpoint SHA-256 is `839408da729ac7e952fb7e0fa606349286155f9e4b02d2abb53047a3a9b47bc8`. The measured ONNX SHA-256 is `40573a4aa8e6bd45f02a7c94fcdaead8835a49b324968d6e9c0347480422588b`.

## Reproduce on the training Mac

Keep the private inputs and pinned environments from the two original experiments. Use fresh destinations. The paths below reproduce the naming scheme. Training needs the reviewed manifests, original images and labels on this machine. A public clone alone can run synthetic tests. Use the dedicated trainer for these partial labels.

```bash
PY=.venv-export/bin/python
export YOLO_OFFLINE=true OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=2 MKL_NUM_THREADS=2
"$PY" scripts/joint_data.py --out data/joint-v1
"$PY" scripts/train_joint.py --data data/joint-v1/joint.yaml \
  --weights data/training/robot-public-v1/weights/last.pt --name joint-v1
"$PY" scripts/joint_data.py --out data/joint-v2 --expanded
"$PY" scripts/train_joint.py --data data/joint-v2/joint.yaml \
  --weights data/training/joint-v1/weights/last.pt --name joint-v2 --epochs 7 --replay
export_detector() {
  "$PY" scripts/export_yolo.py --weights "$1" --output-dir "models/joint-bench/$2" \
    --raw-full --width 512 --height 512
}
export_detector data/training/fuel-aug-v2/weights/best.pt fuel
export_detector data/training/robot-public-v1/weights/last.pt robot
export_detector data/training/joint-v1/weights/last.pt joint
export_detector data/training/joint-v2/weights/last.pt replay
"$PY" -m scripts.compare_joint --extra mounted-extra-v2 --extra mixed-v2 --output data/joint-v1-final
"$PY" -m scripts.compare_joint --prepared data/joint-v2 --joint models/joint-bench/replay/last.onnx \
  --extra mounted-extra-v2 --extra mixed-v2 --output data/joint-v2-final
"$PY" -m scripts.joint_review data/joint-v2-final --earlier data/joint-v1-final
```

Open data/joint-v2-final/review.html locally. Keep the data directories beside it. Use the arrows to compare the same frame and turn on dashed reference boxes. Scores and per-frame outputs are in scores.json and frames.json.

## Next bench check

Build the engine on the target Jetson with its installed TensorRT. Keep the matching export manifest beside it. Build the optional native decoder on the same board.

```bash
bash scripts/build_engine.sh models/joint-bench/replay/last.onnx models/joint-bench/replay/last.engine
bash scripts/build_fuel_decode.sh
```

Use [the preview](../config/joint-preview.yaml) with a supported camera mode. No default profile changes. Measure FUEL-only versus shared on identical recorded clips, including hot runs, dropped frames, memory and capture-to-receipt latency. Record new color and synchronized stereo clips from our own mount with moving robots, loose FUEL, piles, carried balls, walls and long empty stretches. Reserve entire sessions and unseen chassis. Score depth and speed against measured ground truth. Keep the robot passive while qualifying it. See [the capture plan](ROBOT-STEREO.md).
