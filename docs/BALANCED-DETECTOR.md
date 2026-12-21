# Shared robot and FUEL detector, V5

I'd test **standard V5 in passive mode** on the Jetson first. It caught 27 more robot appearances than V4 and drew 61 fewer extra boxes on the full onboard replay. FUEL stayed identical. The part that worries me is the close-up misses. V5 missed **277 of 502** appearances, including two robots right next to the camera in WPI SF1. We still need an independent obstacle check.

![Precision, recall, correct detections and extra boxes on all onboard frames and the fourteen new matches](benchmarks/joint-v5.svg)

## Did we hit both targets?

The goal was to match or beat V3's robot precision, beat V4's robot recall and preserve FUEL in one pass. Precision asks how often our boxes were right. Recall asks how often we found a labeled robot. A robot visible in ten sampled frames counts ten times. All comparisons here use desktop replay.

| All 521 onboard frames | Precision | Recall | F1 | Found | Missed | Extra | False alarms in 186 empty frames |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| V3 | 75.7% | 34.1% | 47.0% | 171 | 331 | 55 | 4 |
| V4 | 60.6% | 39.4% | 47.8% | 198 | 304 | 129 | 25 |
| **V5** | 76.8% | **44.8%** | **56.6%** | **225** | **277** | 68 | 3 |
| V5 calibrated | **80.5%** | 41.0% | 54.4% | 206 | 296 | 50 | 2 |
| V5 motion experiment | 79.7% | 38.2% | 51.7% | 192 | 310 | **49** | **1** |

We reran the exports on identical frames with 512 × 512 padded input, 0.25 confidence, per-class suppression at 0.45 and one-to-one matching at 0.50 IoU. All 467 historical frames and baseline predictions matched the [V4 replay](MOUNTED-DETECTOR.md). A frame with three false boxes counts as one false alarm on the right and three extras. The [aggregate results](benchmarks/joint-v5.json) include the export hashes and all counts.

* Against V4, V5 recovered 42 labels and lost 15. Counting missed and extra robot boxes, 110 frames improved, 37 got worse and 374 tied.
* Against V3, V5 recovered 60 labels and lost six. It made 13 additional false boxes even though precision improved.
* At 0.75 IoU, V3 matched 103, V4 matched 111 and V5 matched 123. On 156 tall appearances (height ≥ 1.35 × width) they matched 50, 55 and 56. For 44 robots covering at least 15% of the image, they matched 12, **21** and **13**. That's a real loss in the part of the image where an obstacle can matter most.
* The original network proposed a usable box for 487 of 502 labels before confidence filtering and suppression. That optimistic ceiling ignores duplicates and competition between objects. Many misses happen even when a box is available.

### Separate matches

The first table includes 198 frames that influenced earlier development. The 14 new matches below are a more useful check. Ten of them came from one team. The first five were scored before we decided to try calibration. The last nine were held back until we had fixed both the primary and calibrated exports. The last five were still unseen when we chose the motion recipe.

| Robot precision / recall | Frames | Labels | V3 | V4 | V5 | Calibrated V5 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Earlier replay | 198 | 181 | 77.0 / 37.0% | 57.8 / 43.1% | 80.5 / 50.3% | 84.0 / 46.4% |
| **14 new matches** | **323** | **321** | 74.8 / 32.4% | 62.5 / 37.4% | 74.4 / 41.7% | **78.2 / 38.0%** |
| Last nine of those 14 | 189 | 178 | 73.0 / 30.3% | 67.3 / 38.2% | **77.9 / 41.6%** | 79.5 / 37.1% |
| Last five of those nine | 85 | 52 | 75.0 / 23.1% | 60.0 / 34.6% | **86.4 / 36.5%** | 89.5 / 32.7% |
| Four new matches outside Team 190 | 103 | 131 | 78.0 / 48.9% | 67.3 / 51.9% | 75.3 / 55.7% | 79.1 / 51.9% |

* **Standard V5** found 134 of 321 on the 14 new matches, 14 more than V4. It made 46 extra boxes to V4's 72. It missed V3's precision by 0.38 percentage points. On the last nine, V5 found 74 of 178 with 21 extras and no false alarms in 74 empty frames. It cleared both targets there even after dropping any one match.
* **Calibrated V5** cleared both targets on all 14 with 122 matches and 34 extras. It recovered 16 V4 misses but lost 14 V4 hits. Its recall lead is just **two labels**. On the last nine it caught two fewer than V4. I'd keep it as the alternative if false alarms become the main problem.
* Removing each of the 14 matches in turn, V5 still beat V4's recall 14 times but met V3's precision only three times. Calibrated V5 met the precision target 14 times and the recall target 13 times. These checks show how much the split matters. They do not establish statistical significance.

<details>
<summary>Per-match results on the new footage</summary>

Each cell shows **robots found / extra boxes**. Labels count visible opponents and alliance partners, including cropped robots. The host robot is excluded.

| Match | Frames | Labels | V3 | V4 | V5 | Calibrated | Motion |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Milstein Q92 | 18 | 14 | 2 / 0 | 4 / 4 | 5 / 0 | 5 / 0 | 4 / 0 |
| Half Hollow Hills playoff 9 | 24 | 35 | 18 / 6 | 18 / 8 | 20 / 7 | 18 / 5 | 16 / 5 |
| Galileo M11 | 29 | 20 | 0 / 3 | 0 / 9 | 2 / 4 | 1 / 3 | 2 / 3 |
| Half Hollow Hills Q20 | 31 | 43 | 22 / 4 | 22 / 11 | 22 / 9 | 21 / 5 | 20 / 5 |
| WPI SF7 | 32 | 31 | 8 / 2 | 8 / 7 | 11 / 5 | 11 / 4 | 11 / 3 |
| Half Hollow Hills playoff 4 | 30 | 39 | 22 / 8 | 24 / 10 | 26 / 8 | 24 / 8 | 24 / 5 |
| Galileo Q96 | 28 | 42 | 9 / 5 | 13 / 4 | 15 / 8 | 14 / 5 | 13 / 4 |
| URI Q31 | 25 | 23 | 8 / 1 | 8 / 4 | 10 / 2 | 8 / 2 | 8 / 1 |
| WPI Q76 | 21 | 22 | 3 / 2 | 5 / 3 | 4 / 0 | 3 / 0 | 3 / 1 |
| URI Q25 | 17 | 7 | 4 / 2 | 4 / 3 | 4 / 0 | 4 / 0 | 4 / 0 |
| WPI SF1 | 24 | 19 | 2 / 0 | 5 / 4 | 6 / 0 | 6 / 0 | 5 / 0 |
| Galileo Q44 | 17 | 8 | 0 / 0 | 2 / 1 | 2 / 0 | 2 / 0 | 3 / 0 |
| Galileo Q106 | 14 | 8 | 3 / 1 | 3 / 1 | 4 / 1 | 3 / 1 | 3 / 1 |
| Ballard M11 | 13 | 10 | 3 / 1 | 4 / 3 | 3 / 2 | 2 / 1 | 3 / 1 |

</details>

## Watch the replay

With the private frames on this Mac, open `data/joint-v5-expanded/review.html` for standard V5, `data/joint-v5-strict/review.html` for calibrated V5 or `data/joint-v5-motion-test/review.html` for the motion experiment. Select **New · All 14 matches** with all frames visible and V4 as the comparison.

* Try **279 / 323**. V5 caught a robot both older versions missed. Now try **274 / 323** from the same match. V4 saw two close robots that V5 missed.
* Blue boxes are robot detections, yellow boxes are FUEL and dashed outlines are labels. Use the arrows to step, T to hide labels and Gains or Losses to inspect changed frames.
* Expand **Precision and recall** to explore robot scores. The plot changes with the slider. The boxes and headline table stay at 0.25. On all 521 frames, at the best measured recall with at least 75% precision, V3 matched 180, V4 matched 159 and V5 matched 238. This describes the replay curve. We kept the deployment cutoff fixed.

## FUEL and the app

Raw box coordinates, raw FUEL scores and decoded FUEL detections were identical across every export on **1,843 of 1,843** replay frames. This measures regressions. Only images with FUEL labels can tell us how many balls we missed.

| FUEL examples | Matched | Missed | Extra |
| --- | ---: | ---: | ---: |
| 1,053 new color practice frames | 4,857 | 1,044 | 273 |
| Seven real mixed crops | 51 | 3 | 0 |
| 12 grayscale gym frames | 8 | 112 | 0 |
| 12 synthetic frames with small balls | 236 | 76 | 15 |
| 12 synthetic frames with medium balls | 312 | 0 | 1 |

All versions reached **94.7% precision and 82.3% recall** on the 5,901 color practice labels. Keep color for FUEL. The grayscale scores are poor. The 521 earlier-game onboard frames contained no labeled FUEL. Every version drew 25 false FUEL boxes across 22 of them.

I also replayed every frame through the application’s OpenCV object pipeline with FUEL grouping off and on. All three V5 exports agreed with their own ONNX Runtime references on 1,843 frames in each mode, within 0.1 px and 0.001 confidence. Each produced 6,142 FUEL boxes before grouping and 3,618 after, including 768 clusters. The check required matching cluster sizes. Grouping runs after inference. It reduces the box count downstream and leaves the number of network evaluations unchanged.

### Failure cases

We separately labeled robots on 85 of the 1,053 color practice images. The other 968 contribute only to FUEL scores.

| Robot scene | Labels | V3 found / extra | V4 | V5 | Calibrated |
| --- | ---: | ---: | ---: | ---: | ---: |
| 39 views of a robot in FUEL | 22 | 3 / 0 | 8 / 3 | 9 / 9 | 7 / 3 |
| 46 low chassis or empty floor views | 21 | 1 / 2 | 2 / 5 | **0 / 25** | **0 / 17** |
| 150 wide broadcast frames | 598 | 491 / 110 | 491 / 103 | 486 / 125 | 481 / 105 |

On the low chassis the only visible part was often a short red bumper. Some detections stretched from it to a workbench. Others landed on yellow balls. We found some older public labels that marked balls as robots. The motion experiment also missed all 21 low chassis labels. The next training footage should prioritize bumper-only views, robots entering from the edges and empty floor with balls, taken from the actual mount.

### Motion, light and speed

We applied the same change after resizing each of the 521 onboard frames and 85 mixed practice frames. In each condition all exports kept the same raw boxes and FUEL predictions across models. That covers 2,424 checks per candidate including the reference. Blur and brightness can still change the predictions themselves.

| Onboard condition | V3 found / extra | V4 | V5 | Calibrated | Motion |
| --- | ---: | ---: | ---: | ---: | ---: |
| Reference | 171 / 55 | 198 / 129 | 225 / 68 | 206 / 50 | 192 / 49 |
| 60% brightness | 171 / 55 | 193 / 133 | 218 / 90 | 197 / 63 | 191 / 51 |
| 3 px horizontal blur | 116 / 28 | 145 / 126 | 178 / 59 | 159 / 39 | 159 / 34 |
| 7 px horizontal blur | 22 / 1 | 29 / 94 | 80 / 24 | 66 / 16 | 63 / 11 |

A 7 px horizontal blur cut V5 from 225 to 80 matches. We need real turns at game speed to set exposure. Artificial blur alone cannot reproduce shutter behavior.

Warm four-thread ONNX Runtime CPU on the development Mac, rotating model order. All timings cover the forward pass and decoding. The 1,843-frame run shared the computer with other work. An earlier idle rerun reproduced the first 1,591 prediction records byte for byte.

| Detector | 1,843 frames median / p95 | Earlier idle median / p95 |
| --- | ---: | ---: |
| V3 | 18.59 / 21.29 ms | 14.18 / 15.48 ms |
| V4 | 18.60 / 21.06 ms | 14.16 / 15.59 ms |
| V5 | 19.23 / 21.78 ms | 14.64 / 16.01 ms |

The V5 ONNX is 9,847,332 bytes, up 158,558 bytes from V4. Timings exclude capture, image packing, grouping, stereo depth, tracking, NetworkTables and the dashboard. Jetson TensorRT speed and numerical agreement remain unmeasured. No device, competition image or live default changed.

## What we trained

A frame can have 5,376 candidate boxes and still miss the robot right in front of the camera. V4 often had a box in the right place but gave it too little confidence. Just lowering the cutoff also picked up the intake, walls and pieces of the field. So I kept the existing boxes and taught a small classifier to score the candidates again.

```text
Left camera image → 512 × 512 RGB with padding → shared YOLO26n features
         ┌────────────────────────┴─────────────────────────┐
         │                                      Five existing feature maps
   Original box, FUEL and                      at each of three image scales
   robot score at each location                    224 / 288 / 416 channels
         │                                               ↓
         │                                      40 hidden units and SiLU
         │                                      + 0.30 × old robot logit
         │                                      + scale-specific offset
         │                                               ↓
         │                                       New robot probability
         └────────────────────────┬─────────────────────────┘
                    Keep both original scores if FUEL ≥ 0.25
                    Otherwise use the new robot probability
                                  ↓
              1 × 6 × 5,376  [cx, cy, width, height, FUEL, robot]
                                  ↓
               Class winner → per-class NMS → detections
```

V3 and V4 each fit 195 parameters. V5 fits 37,363 across three small classifiers. At each stride it reuses the neck features and intermediate classification and box features from the same forward pass. Export folds normalization into a 1×1 convolution and uses two extra fixed channels for the original robot logit. The identity `SiLU(x) − SiLU(−x) = x` keeps the whole branch in two 1×1 convolutions per stride. The output and class order stay the same. There is no second detector or new limit on how many balls can appear. We scored individual boxes and checked grouping separately. Stereo range and temporal tracking are outside this replay.

**Why protect both scores?** Increasing the robot score can steal a FUEL detection when the decoder picks one class per box. The guard keeps those competitions unchanged for any FUEL score at or above 0.25. A lower deployment cutoff needs a new check. TensorRT precision and camera behavior still need their own checks.

### Where the frames came from

| Source | Fit | New replay | Notes |
| --- | ---: | ---: | --- |
| [Robot camera archive](https://huggingface.co/datasets/wt200999/apriltag-dataset/tree/527979f5ee524ea769cf1d15a948fa19d389129c) · [source manifest](https://github.com/willtoth/apriltag_dataset/blob/41043c21abe310df9c367be40048911ceb4a9e77/data/manifest.json) | 106 | 323 | Grayscale. URI, Southern Maine, Ballard and THOR East for fitting. Fourteen other matches for comparison. |
| [2024 FRC NoteDetection](https://www.kaggle.com/datasets/nithilanr/2024-frc-notedetection-dataset) | 55 | 0 | Color Charged Up intake views from the training archive, with 110 redrawn robot boxes. Host team unknown. Grouped with similar 2023 POV footage. |
| Same camera archive, WPI qualification matches 10, 25, 37 and 48 | 42 | 0 | Low stationary sideline views, 127 boxes. Counted separately from onboard frames. |
| [Team Paradox 2102 Parallax](https://huggingface.co/datasets/TeamParadox/parallax-det-v5) and NoteDetection | 814 | 0 | 291 and 523 additional broad-view training frames with 1,719 existing boxes. Label quality varies. See [pilot sources and licensing](ROBOT-PILOT.md). |
| [Boomermath FUEL validation archive](https://drive.google.com/file/d/1T-vliswXpQIomMncb-S1MTWgJmATIHmB/view) | 0 | 1,053 | Color practice footage with 5,901 ball labels after removing 32 very similar images. Additional robot annotations on 85 of these frames. |

The table covers the new sources for the primary fit and replay. The [V4 notes](MOUNTED-DETECTOR.md) cover the earlier data. We also used 137 extra frames from the camera archive to train the motion experiment and 93 for calibration. In total we reviewed **714 new onboard frames with 699 robot labels**. Sideline footage, broadcasts, synthetic crops and FUEL practice frames are counted separately.

| Camera split in collection order | Frames | Labels | What it was used for |
| --- | ---: | ---: | --- |
| Main fit | 161 | 201 | 106 grayscale and 55 color images |
| First three matches | 71 | 69 | Milstein Q92, Half Hollow Hills playoff 9, Galileo M11 |
| Two later checks | 63 | 74 | Half Hollow Hills Q20, WPI SF7 |
| Calibration only | 93 | 79 | Half Hollow Hills Q5, URI Q39, Galileo M8, WPI Q62 |
| Four confirmation matches | 104 | 126 | Half Hollow Hills playoff 4, Galileo Q96, URI Q31, WPI Q76 |
| Extra fit for the motion experiment | 137 | 98 | Galileo Q33/Q71/Q82/Q17, Southern Maine F2/SF7, Ballard Q48 |
| Last five matches | 85 | 52 | URI Q25, WPI SF1, Galileo Q44/Q106, Ballard M11 |

The new test panels were labeled visually by an AI assistant before viewing their predictions. The boxes include visible parts of robots cut off by the edge and exclude the host robot. Close calls, tiny robots and occlusions need a second human review. Timestamps are incomplete. This is a replay of sampled frames, so a robot seen in ten frames counts ten times. The displayed frame order cannot establish tracking performance or distinguish a one-frame miss from a sustained loss.

We held out whole matches and checked content hashes, camera group assignments and near duplicates including reflections. The same team, camera or venue can recur. In particular all five latest drives came from Team 190. The 14 new matches are a better check than the original 198 frames, which influenced development. Earlier versions saw related material from public collections. This does not measure accuracy on the 1086 stereo mount.

### Fit details

* The pinned [V2 parent](JOINT-DETECTOR.md) supplies all frozen features. A total of 222 onboard originals plus 42 sideline originals contributed 12 views each. The 1,495 joint replay images, 927 restored pilot examples and 814 extra examples contributed two views each. That makes **3,500 training entries and 9,640 views**. Augmentations include horizontal flips, scale, cropping, exposure, grayscale and blur.
* At each scale V5 estimates the overlap of each existing box with its nearest labeled robot. The target mixes absolute IoU quality (82%) with how close the box is to that robot’s best overlap (18%). Many good boxes on one easy target receive less weight each. Background sampling includes low-confidence candidates and empty scenes. The fit skips candidates protected by the FUEL guard.
* Each stride gets 560 AdamW updates, a one-cycle schedule peaking at 0.003, batch size 1,600, dropout 0.30, 40% broad replay and 60% onboard or sideline examples. The base seed is 6019. Predictions add logit offsets of −1.2, −0.9 and −1.5 at strides 8, 16 and 32. The same offsets apply to every camera.
* Selection used grouped development folds, with each scored camera group omitted from fitting and normalization, plus Jackson as development only. The final fit uses every training group. It never trains on Jackson. The 151 broadcast and 231 auxiliary development frames help check for regressions on other viewpoints. They are separate from the final comparison.
* Across 177 development frames the chosen settings produced 84 matches, 22 extra boxes and 92 misses. We tested different widths, objectives, seeds, feature combinations and calibration offsets. A second complete fit reproduced the ONNX, weights and training receipt byte for byte. The ONNX preview agreed on all threshold decisions across the 382 development checks, with maximum robot probability difference below 0.000001. Another 35 checks compared decoded boxes and confidences against OpenCV DNN.

### Calibration and the motion experiment

* **Standard** was frozen before scoring the new drives. We explored other fits on development only. A wider alternative made 115 correct detections and 98 extra boxes where standard made 107 and 33. A separate label review changed robot counts on 123 of 163 training images. The revised fit did worse on the grouped development check. Those attempts stayed out of the final model.
* **Calibrated** uses the same learned weights. We pooled 177 grouped development frames with 93 fresh calibration frames from four other matches. We tried global robot logit adjustments of zero through −0.50 in steps of 0.05. We chose the most matches with at least 80% pooled precision and 75% on the four added drives, breaking ties with the smallest adjustment. The selected −0.20 shift changed 107 matches and 33 extras to 94 and 20. The guard and 0.25 confidence cutoff stayed fixed. This is a score adjustment, separate from lens calibration.
* **Motion** refit only stride 16 with 1,644 additional views from 137 onboard frames plus 1,077 blurred views. Strides 8 and 32 still use the original 9,640 views. The 12,361-view middle branch ran 720 updates with seed 12511. The same calibration rule chose −0.30 and gave 95 matches with 17 extras on development. We fixed the recipe and selection rule before looking at predictions for the final five matches. We required both targets on the full and 14-match sets, at least standard V5's precision and recall on the full set, equal FUEL and better 7 px blur results. It missed the recall requirement and found 63 robots under heavy blur compared with standard V5's 80. Standard stays first.

## Reproduce the comparison

The public code and [score file](benchmarks/joint-v5.json) omit private images, annotations, model weights and generated players. Use the existing private training workspace and the exact V2 parent, V3 and V4 exports. Keep the approved manifests, original input files, `fuel-regression-v5/robot-review.json` and `joint-v4-final/frames.json`. Public source links alone cannot reproduce our annotations. The scripts verify input fingerprints, split membership and model hashes. Use fresh output directories to avoid replacing a previous run.

On this Mac the export environment used Python 3.12.14, PyTorch 2.8.0, NumPy 1.26.4, ONNX 1.19.1, ONNX Runtime 1.23.2 and OpenCV 4.10.0. The project environment runs the app tests. Keep the Jetson's NVIDIA libraries separate.

```sh
export OMP_NUM_THREADS=2 VECLIB_MAXIMUM_THREADS=1
py=.venv-export/bin/python
bench=models/joint-bench
"$py" -m scripts.robot_features
"$py" -m scripts.train_balanced --out "$bench/balanced-v5"
"$py" -m scripts.calibrate_robot --out "$bench/balanced-v5-calibrated"
"$py" -m scripts.calibrate_robot --motion-cache data/v5-extra-cache --out "$bench/balanced-v5-motion"
```

Before building features in a fresh private workspace, prepare the FUEL images with `python -m scripts.prepare_fuel_regression /path/to/frc.tar.gz`. It extracts the pinned validation subset and screens duplicates. Restore the separate robot review before training. It cannot infer robot labels from ball labels.

```sh
set -e
replay_detector() {
  graph="$bench/$1/last.onnx"
  dest="data/joint-v5-$2"
  "$py" -m scripts.compare_mounted --model "$bench/guarded-v3/last.onnx" \
    --v4 "$bench/scale-v4/last.onnx" --v5 "$graph" --replicate --output "$dest"
  .venv/bin/python -m scripts.mounted_report "$dest" --previous data/joint-v4-final
  "$py" -m scripts.robot_curve --v5 "$graph" "$dest"
  .venv/bin/python -m scripts.mounted_review "$dest"
  "$py" -m scripts.stress_mounted --v5 "$graph" "$dest"
  "$py" -m scripts.check_joint_runtime "$dest" "$graph"
  "$py" -m scripts.check_joint_runtime "$dest" "$graph" --group-fuel
}
replay_detector balanced-v5 expanded
replay_detector balanced-v5-calibrated strict
replay_detector balanced-v5-motion motion-test
.venv/bin/python -m scripts.summarize_balanced data/joint-v5-expanded \
  data/joint-v5-strict docs/benchmarks/joint-v5.json --motion data/joint-v5-motion-test
.venv/bin/python -m pytest -q
```

The summary checks the model, the exact same rows and earlier predictions, all FUEL comparisons, stress results, curve fingerprints and paired app results when present. The full hashes are in the score file. Standard starts with `440bf66f6c6a`, calibrated with `078644497853` and motion with `dfee66f8939f`.

### Before any driving test

1. Review the close, cropped and ambiguous boxes with a teammate. Record new synchronized left and right color frames from the actual 1086 mount with capture times, exposure, camera calibration and robot motion. Hold out entire sessions.
2. Include an empty floor, isolated balls, dense piles, a low chassis, tall robots, wall reflections and a robot crossing close during a turn. Label all visible robots and FUEL in the left image. Keep right images paired for depth. Leave uncertain frames marked for review.
3. Replay the exact Jetson engine with `scripts.check_joint_runtime` and its matching engine manifest. Compare grouping both ways. Then measure end-to-end capture age, dropped frames, depth errors and sustained misses on the actual mount. The current detector consumes one color view. Stereo distance and velocity belong to the downstream system.
4. Log passively first. Treat missing detections and invalid depth as unknown. Keep independent obstacle and stop checks in place. No autonomous motion was tested here.
