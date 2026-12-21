# V7 onboard robot detection and tracking

The frame I’d show the team first is Southern Maine, onboard replay frame 314. There’s a low robot at the bottom left right next to the wall. V5 and V6 both missed it. V7 found it, though its box included some of the wall. Then look at the 14 final clips. With tracking on, V6 and V7 got the exact same counts. I’d keep V7 in passive testing and log what the intake hides before we rely on it for driving.

[Counts, runtime checks and model hashes](benchmarks/joint-v7.json) · [V6](CLOSE-DETECTOR.md) · [V5](BALANCED-DETECTOR.md)

## What actually improved?

We ran the same 521 onboard images in the same order. Each model gets one forward pass. Standard uses confidence 0.25 and per-class suppression at 0.45 IoU. The spatial rules lower the robot cutoff to 0.235 and combine near-contained proposals with a common bumper edge. No history crosses between these images. We matched boxes one-to-one in descending confidence order at intersection over union (IoU) of at least 0.50. A robot seen in ten frames counts ten times.

| Robot detector | Found out of 502 | Extra boxes | Precision | Recall | Empty frames with a false alarm out of 186 |
| --- | ---: | ---: | ---: | ---: | ---: |
| V5 standard | 225 | 68 | 76.79% | 44.82% | 3 |
| V6 standard | 230 | 67 | 77.44% | 45.82% | 4 |
| V7 standard | 233 | 71 | 76.64% | 46.41% | 3 |
| V5 spatial | 230 | 53 | 81.27% | 45.82% | 5 |
| V6 spatial | 230 | 59 | 79.58% | 45.82% | 4 |
| V7 spatial | 235 | 65 | 78.33% | 46.81% | 6 |

The trained model alone found three more robots than V6 and added four extra boxes. With the spatial rules, V7 recovered nine appearances V6 standard missed and lost four V6 had. Against V5 standard the count was 17 gained and seven lost. V7 spatial beats both standard baselines on precision and recall. **At equal processing, V7 leads recall and loses precision.** It also caused more empty-frame alarms. I wouldn’t call that a clean win.

We used the historical frames, WPI panoramas, practice clips and broadcast views for development. We excluded Milstein Q67 from V7 model tuning and used its earlier clips to tune the tracker. These numbers describe development performance. They can overstate how well the model will work at another event.

### Where it still fails

Each cell gives matches / extra boxes. The first three columns compare the model weights at the standard cutoff. The final column isolates the effect of turning on the spatial rules for V7.

| Reviewed set | V5 | V6 | V7 | V7 spatial |
| --- | ---: | ---: | ---: | ---: |
| 14-match subset of historical replay, 321 appearances | 134 / 46 | 137 / 42 | 141 / 44 | 142 / 35 |
| WPI panoramic views, 80 | 37 / 10 | 34 / 15 | 38 / 12 | 37 / 14 |
| Bare drivebase practice, 21 | 0 / 25 | 5 / 23 | 7 / 22 | 4 / 28 |
| Robot with FUEL, 22 | 9 / 9 | 12 / 8 | 12 / 13 | 12 / 16 |
| Wide broadcast, 598 | 486 / 125 | 490 / 133 | 486 / 130 | 489 / 140 |
| Eight reserved Maryward and championship practice images, 7 | 1 / 1 | 1 / 1 | 1 / 1 | 1 / 1 |

- Merging two boxes can turn a good low chassis box into a poor one. On the 46 bare-base practice images, that trade cost three matches. On the historical set, V5, V6 and V7 standard found 13, 17 and 17 of 44 robots occupying at least 15% of the picture. Area is only a rough proxy for distance.
- All three struggled with the new obstructed camera views. In the final video clips, V7 missed all nine scored frames at 2830–2838 and all nine at 4520–4528. Most of the other robot was hidden by the camera robot. Those two bursts account for 18 of the 21 misses. Some edge labels are judgement calls.
- **Next data I’d get** is a complete match from a different event with the intake in several positions, an opposing robot crossing behind it, low chassis emerging at both image edges, and identical passes with no opponent. Keep one whole match and camera out of tuning. Label visible opponent extent, frame time and the same robot ID across gaps. A fixed mask over the intake would hide real robots passing behind it.

## Did time help?

We used [Team 9483’s Milstein Q67 onboard video](https://github.com/Team-6907/u2024_game_piece_detection/blob/80bf9ca2a10d8334c4ec342422e3d8e8313871dc/video/input/FRC%209483%20Robot%20POV%20-%202024%20Milstein%20Q67.mp4). The source runs at 30000/1001 frames per second. We decoded original frame indices, cropped off the 52-row score strip and checked each 640 × 308 image against its review hash. Short runs use keyframe boxes interpolated between reviewed positions and checked in contact sheets. Blank annotations count as negatives only when reviewed. Unlabeled context can initialize tracks and never earns points.

**Final check** — we fixed the rules and then scored 14 more nine-frame bursts with eight preceding context frames per burst. All 238 frame indices are separate from the earlier 470, including context. These are nearby moments from the same match. There are 126 scored frames with 48 appearances and 78 empty frames. The repeated views make a change of one match look like 2.08 percentage points of recall.

| Detector | Standard found / extra | Spatial found / extra | Tracked found / extra | Tracked precision | Tracked recall |
| --- | ---: | ---: | ---: | ---: | ---: |
| V5 | 26 / 10 | 26 / 9 | 26 / 8 | 76.47% | 54.17% |
| V6 | 27 / 10 | 27 / 9 | 27 / 7 | 79.41% | 56.25% |
| V7 | 26 / 9 | 27 / 8 | 27 / 7 | 79.41% | 56.25% |

The extra V7 match came from spatial processing. History removed one more false box. In frames 2866, 2867 and 2868 the blue bumper has track 12, disappears for one frame, then gets track 12 back. We didn’t publish an imaginary detection during the gap. The ID also changed once in 22 adjacent pairs where we matched a visible robot in both frames. These clips have at most one labeled opponent each. We still need crossings to measure identity swaps in traffic.

**Tracking development** — the earlier 470 frames included 333 context frames, 38 legacy scored frames and 99 newly scored frames from 11 bursts. The 38 are already in the historical count. On the new 99 with 96 appearances, raw V7 had 66 matches and 35 extras. The first tracker let a single good frame support a score as low as 0.12. It got 68 matches and 43 extras, including our own hardware. The next version with duplicate handling got 66 and 32. The final version got 66 and 23. On those same 99 frames tracked V5 had 67 and 15, tracked V6 had 66 and 20. V5 was better on this set.

## What runs on the camera?

```mermaid
flowchart LR
    A[RGB image and capture time] --> B[Letterbox to 512 × 512]
    B --> C[Frozen shared backbone]
    C --> D[Box coordinates and FUEL score]
    C --> E[V7 robot score at strides 8, 16, 32]
    D --> F[Protect FUEL scores at 0.25 and up]
    E --> F
    F --> G[One tensor with 5376 proposals]
    G --> H[FUEL boxes and optional grouping]
    G --> I[Robot boxes and duplicate handling]
    I --> J[Match to predicted boxes on this camera]
    K[Recent observations up to 100 ms] --> J
    J --> L[Observed robot boxes and local IDs]
    J --> K
```

The ONNX model is 10,092,231 bytes. Input is a normalized RGB tensor shaped `[1, 3, 512, 512]`. Its output is `[1, 6, 5376]` with center x, center y, width, height, FUEL score and robot score. The exporter combines the trained classifiers before the sigmoid into the same graph. It keeps the original competition between classes when the FUEL score is at least 0.25. There is one inference pass for both classes.

The tracker is optional. Each camera has its own state. It estimates image-plane velocity from center displacement and capture time, blending 60% of the latest velocity with 40% of the previous estimate. The velocity only helps choose a matching observation. The reported box always uses this image.

1. Keep FUEL decoding and grouping unchanged. On the robot branch, merge near-contained boxes only when their bottoms and horizontal centers agree.
2. Match strong candidates first. A new robot under 0.28 during a continuous stream needs a second sighting. Cold starts use the spatial result immediately.
3. A current robot proposal from 0.18 to below 0.235 can continue a track with two prior strong sightings and a score of at least 0.40 in the past 100 ms. Require at least 0.52 overlap with the predicted box, a 2% image margin and no duplicate. Weak observations cannot extend the deadline.
4. Expire tracks after 100 ms without a strong observation. Reset history at cuts, backwards or repeated timestamps, resolution changes, and stale or failed app frames. The app passes monotonic capture seconds. Direct callers must pass `detector.process(frame, captured=seconds)`.

The result adds `robot_track_id` and `temporal_recovery` to robot detections. IDs belong to one camera session. They have no field coordinates, metric speed or team identity. Use calibrated stereo or another independent range observation to estimate clearance. A missed detection leaves clearance unknown.

## Training and sources

We added **183 original onboard images and 114 robot boxes** to the V6 training inputs. These came from the [camera archive on Hugging Face](https://huggingface.co/datasets/wt200999/apriltag-dataset/tree/527979f5ee524ea769cf1d15a948fa19d389129c) and its [source manifest](https://github.com/willtoth/apriltag_dataset/blob/41043c21abe310df9c367be40048911ceb4a9e77/data/manifest.json). Of those images, 86 had at least one labeled opponent and 97 had none. All 183 source hashes were distinct. We supplied the robot labels. We didn’t use tag boxes as robot labels.

- 137 frames with 98 boxes came from seven additional Team 190 drives at Galileo, Southern Maine and Ballard. These had been set aside for an earlier experiment and were outside the standard V5 and V6 fits.
- 46 more reviewed images with 16 boxes include Team 190 at URI, Southern Maine and Ballard plus THOR East, PNW, Ontario and Einstein. Of these 46, 32 contain no labeled opponent. We screened originals and reflections against prior images with perceptual hashes. Teams, matches and events can still overlap. We kept the eight other camera examples separate.
- Twelve views per added image gave 2,196 extra training views, bringing the total to 13,515 including augmentation. The two quality-aware robot classifiers used 56 and 48 hidden units, 920 and 840 updates per scale and seeds 7108 and 7919. Box regression, the shared backbone and FUEL stayed frozen. We didn’t train on the continuous Q67 clips.
- For stride 8 we combined 70% V5 and 15% of each new classifier. Stride 16 uses half V5, half the first fit and a bounded adjustment for proposals wider than twice their height. Stride 32 keeps V6. The final logit offsets are 0.05, 0.04 and 0.00. We tried multiple combinations on development images. Re-exporting the two saved fits reproduced the frozen ONNX hash.

## FUEL, speed and robustness

On 1,053 color practice images, each model found 4,857 of 5,901 labeled balls, missed 1,044 and drew 273 extra boxes. That gives **94.68% precision and 82.31% recall**. We compare individual balls before grouping. The unlabeled parts of other datasets don't count toward FUEL accuracy.

The reference runs checked identical raw geometry and FUEL scores plus identical decoded FUEL boxes and scores across the 1,913 historical and panoramic images, eight reserved images, 708 video frames and 2,028 altered inputs. The 38 original Q67 frames occur twice. These are regression checks with repeated content. They are not independent test examples.

| Desktop ONNX forward pass and decode | Median | 95th percentile |
| --- | ---: | ---: |
| V5 | 19.36 ms | 25.21 ms |
| V6 | 19.44 ms | 25.36 ms |
| V7 | 20.13 ms | 26.31 ms |

We rotated the model order. The numbers exclude capture, preprocessing, tracking, AprilTags and transport. V7's additional robot processing took 0.13 ms median and 0.25 ms p95 across the 470 development video frames. On the final 238 frames it took 0.03 ms median and 0.26 ms p95. These are desktop measurements. We haven’t measured TensorRT, camera latency or concurrent AprilTags with V7 on the Jetson.

We reran the standard models with three synthetic changes to the same 676 images. Here are matches / extra boxes on the 521 historical onboard frames within each run.

| Input change | V5 | V6 | V7 |
| --- | ---: | ---: | ---: |
| 60% brightness | 218 / 90 | 221 / 94 | 229 / 98 |
| 3 px horizontal blur | 178 / 59 | 188 / 59 | 190 / 71 |
| 7 px horizontal blur | 80 / 24 | 80 / 25 | 93 / 43 |

Heavy blur cost V7 140 matches relative to clean input. Under that blur it beat V6 by 13 matches and added 18 extra boxes. I’d start the next camera test with exposure and motion blur measurements.

The OpenCV app agreed with the ONNX reference in both individual and grouped FUEL modes on all 1,913 stills with tracking off and with a fresh tracker per still. It also matched on 470 development and 238 final video frames with tracking on, including the IDs and recovery flags. App comparison allows 0.1 px box error and 0.001 score error. Reference FUEL parity was exact.

## Replaying the comparison

On the training Mac, open `data/joint-v7-replay/index.html`. The first screen uses standard settings for all three models. Select **Lost vs first column** to see what regressed. Choose **Final check** and **V7 · standard / spatial / tracking** to isolate each change. Use the arrow keys to step through the reviewed frames. The player slows down the clips and skips unscored context. Predictions were calculated in source order with that context included.

The app ships with tracking off. Example settings for a local object pipeline follow. The existing runtime supplies capture times. No new Java API or NetworkTables transport is required to run the replay.

```yaml
backend: opencv_onnx
model_path: models/joint-bench/drive-v7/last.onnx
input_size: [512, 512]
task: detect
output_format: yolov8_raw
labels: [fuel, robot]
confidence_threshold: 0.25
iou_threshold: 0.45
temporal_robots: true
group_fuel: true
```

Run from the Custom-Vision root with the private reviewed sources, manifests, earlier checkpoints and local feature caches. The new manifest at `data/drives-v7/fit/index.json` stores the relative image filename, group, source URL, source and processed hashes, and YOLO labels in `rows` as `1 center_x center_y width height` normalized to the processed image. A reviewed empty image uses an empty list. The two video manifests store source frame indices, verified image hashes and pixel corner coordinates in `boxes` for labeled frames. Missing `boxes` means context only.

Training and comparison expect new output directories. Use a fresh working copy of the private inputs for a rerun. Keep the frozen models to reproduce the reported comparisons. A refit on another environment may change the model hash. The historical early tracker attempts are archived separately and included in the report when available.

```sh
py=.venv-export/bin/python

# Prepare and train only in a fresh workspace.
"$py" -m scripts.drive_data
"$py" -m scripts.train_drive

# With all three pinned exports and original reviewed footage.
for panel in replay challenge motion confirm stress
do
  "$py" -m scripts.compare_drive "$panel"
done
"$py" -m scripts.drive_profile
model=models/joint-bench/drive-v7/last.onnx
"$py" -m scripts.check_joint_runtime data/joint-v7-replay "$model" --version v7
"$py" -m scripts.check_joint_runtime data/joint-v7-replay "$model" --version v7 --group-fuel
"$py" -m scripts.drive_runtime
"$py" -m scripts.drive_report
"$py" -m scripts.drive_viewer
.venv/bin/python -m pytest
```

Git contains the code, aggregate report and documentation. The camera footage, private annotations, weights, feature caches and viewer containing the replay results stay local. No boot image, live camera, robot code or competition profile changed.
