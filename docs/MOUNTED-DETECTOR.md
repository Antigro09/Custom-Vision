# Robot-mounted detection, V2 through V4

See the [V5 comparison](BALANCED-DETECTOR.md) for the current passive replay candidate. Among these earlier versions, V4 was the choice for passive replay. It found 16 more robots than V2 in the onboard footage and made 19 fewer extra boxes. V3 is worth keeping because it had the fewest false alarms. None of these is reliable enough to tell the swerve that a lane is clear.

## What changed in the footage

These are detections of other robots. A robot visible in ten frames contributes ten labels. No claim about unique robots, distances or independent trials.

| 198 robot-camera frames, 181 labels | V2 | V3 | V4 |
| --- | ---: | ---: | ---: |
| Matched | 62 | 67 | **78** |
| Missed | 119 | 114 | **103** |
| Extra boxes | 76 | **20** | 57 |
| Precision | 44.9% | **77.0%** | 57.8% |
| Recall | 34.3% | 37.0% | **43.1%** |
| F1 | 38.9% | **50.0%** | 49.4% |
| False alarms on 73 frames with no other robot | 27 | **1** | 13 |
| Tall robots matched, 34 labels | 11 | 13 | **14** |
| Large robots matched, 10 labels | **8** | 6 | **8** |

Each cell below gives matches / labels, then extra boxes in parentheses. An extra box can come from a real robot if the box is badly placed. Tall means height at least 1.35 times width. Large means at least 15% of the image. Both are image measurements.

| Scene | Frames | V2 | V3 | V4 |
| --- | ---: | ---: | ---: | ---: |
| 9483 Milstein, color | 38 | 21/31 (16) | 24/31 (4) | 24/31 (8) |
| 4451, 5406 and 190, monochrome | 38 | 13/29 (10) | 13/29 (4) | 16/29 (8) |
| 587 intake GoPro, color | 29 | 7/37 (10) | 5/37 (1) | 8/37 (6) |
| SCR close match | 30 | 8/27 (14) | 10/27 (3) | 11/27 (10) |
| Southern Cross compilation | 42 | 3/35 (21) | 4/35 (6) | 6/35 (18) |
| Half Hollow Hills playoff 6 | 21 | 10/22 (5) | 11/22 (2) | 13/22 (7) |
| All onboard | 198 | 62/181 (76) | 67/181 (20) | 78/181 (57) |
| REBUILT broadcast | 150 | 496/598 (125) | 491/598 (110) | 491/598 (103) |
| Manual 2024 | 63 | 43/52 (6) | 34/52 (1) | 43/52 (6) |
| REBUILT mixed crops | 7 | 7/7 (0) | 6/7 (1) | 7/7 (1) |

The first 76 onboard frames were already in the [V2 comparison](JOINT-DETECTOR.md). The next 59 were held out from V3 fitting. Those results informed the V4 work. The last 63 were new for V4. On those 63 alone, matches went from 13 to 19 of 57 and extras from 26 to 25 versus V2. Southern Cross shares an event with SCR. We excluded the repeated match at the end of the compilation. Half Hollow Hills is the cleaner new-venue check and V4 also made two more extra boxes there. Every result here is a development measurement.

**Where the misses come from.** Across the full 5,376-box grid, 178 of 181 onboard targets had at least one box with IoU ≥ 0.50 even after excluding locations reserved for a FUEL winner. Only 78 ended up matched with V4. That first count ignores confidence, duplicates, mutual conflicts and suppression. It is an optimistic ceiling. The next thing I’d work on is distinguishing the right candidates from the frame, truss and partial bumpers. Lowering the cutoff blindly risks more false obstacles.

## The FUEL check

Raw coordinates, raw FUEL scores and decoded FUEL boxes with their confidence scores matched V2 exactly on **467/467** frames in ONNX Runtime. All 333 original V2 frame annotations and decoded predictions matched the previous run. That checks for regressions. It says nothing about objects V2 already missed.

| FUEL scene | Frames | Every model | Extra boxes |
| --- | ---: | ---: | ---: |
| Color practice | 9 | 23/23 | 0 |
| Actual mixed REBUILT crops | 7 | 51/54 | 0 |
| Grayscale REBUILT gym | 12 | **8/120** | 0 |
| Synthetic small piles | 12 | 236/312 | 15 |
| Synthetic medium piles | 12 | 312/312 | 1 |

The gym clip looks like a moving low-mounted camera. The mount and host are unconfirmed, so it is separate from the 198 frames. It shows how badly all three can miss distant or clustered targets. It cannot isolate the effect of grayscale from ball size, occlusion or camera angle. Keep OD on the color left camera. Use monochrome for tags. There were 9 extra FUEL boxes in the 198 historical onboard frames and 3 in manual 2024. Broadcast only has robot labels. FUEL parity there checks consistency, never accuracy. Synthetic piles reuse textures and stay separate. These counts precede grouping, tracking and range checks.

## One model per frame

```text
Left image → letterbox 512 × 512 → one YOLO26n backbone and neck
                                      ↓
                   64 × 64        32 × 32        16 × 16
                   stride 8       stride 16      stride 32
                   64 classification features per location
                                      ↓
              existing box   V2 FUEL   V2 robot   refitted robot
                                      ↓
                    FUEL ≥ 0.25  → keep original class scores
                    FUEL < 0.25  → use refitted robot score
                                      ↓
               [1, 6, 5376] → class winner → within-class NMS
                       ↙                             ↘
            FUEL boxes and groups                robot boxes
```

V3 and V4 are separate training runs from the same V2 parent. The fitter updates 195 numbers, one row of 64 classifier weights and one bias at each stride. The shared features, original filters and box regression stay frozen. Each final classifier convolution now computes one extra internal score. The public output remains center x, center y, width, height, FUEL score, robot score. The two added versions each cost 1,051 more ONNX bytes than V2. There is no second detector, extra crop pass or new detection cap.

An early refit kept raw FUEL scores identical but changed the winning class on enough locations to change FUEL output on 101 broadcast frames. That candidate failed. Keeping both original scores where FUEL reaches 0.25 fixed it without changing the trained correction. This protection assumes a deployment cutoff of at least 0.25. Recheck precision after TensorRT conversion.

### Training inputs

The new collection has 205 reviewed frames. 61 went into fitting with 76 robot boxes and 15 negative views, 10 into development and 134 into evaluation. A vision assistant drew boxes and audited them without detector predictions. The second review removed reflections, added partly hidden robots and skipped ambiguous frames. Edge boxes, tiny robots and grayscale FUEL labels still need human review.

| Private source group | Frames | Role |
| --- | ---: | --- |
| [Greg Zetko, FRC Robot POV](https://universe.roboflow.com/greg-zetko-6wpfk/frc-robot-pov) | 4 | Train. Color sample images with new robot labels, [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). Camera team unknown. |
| [Archived onboard images](https://huggingface.co/datasets/wt200999/apriltag-dataset/tree/527979f5ee524ea769cf1d15a948fa19d389129c) | 57 | Train. 1778 PNW finals 24, 7028 Einstein 16, THOR East playoff 8, 9062 Ontario 9. Monochrome. Removed score overlays and insets where present. |
| Jackson District | 10 | Development only, 9 robot labels. |
| [Team 587 GoPro by corellian](https://www.chiefdelphi.com/t/recording-pov-match-footage/394111/3) | 29 | Evaluation only. Intake mechanism, occlusions and orange CARGO. |
| SCR, Southern Cross and Half Hollow Hills | 93 | Evaluation only. Three sources, two venues. |
| REBUILT gym | 12 | Grayscale evaluation only. Held out the matching gym sequence as well. |

Jackson, SCR, Southern Cross, Half Hollow Hills and the gym are from the same [public archive](https://github.com/willtoth/apriltag_dataset/blob/41043c21abe310df9c367be40048911ceb4a9e77/data/manifest.json). Some filenames lost timestamps. Never assume archive order is a video timeline. The collection describes model training use. Underlying footage rights are mixed or unconfirmed. Keep images, labels, reviews, predictions and weights private. Public code and aggregate results only. See [the earlier sources](ROBOT-PILOT.md) for original robot annotations.

A source group stays together. We check hashes and label bounds and reject close perceptual matches across splits, including mirrored variants. This does not guarantee distinct teams or unseen venues. Older models already saw some of the same teams.

### Fitting and selection

- **V3** used 1,495 V2 training frames plus 366 transformed views of the 61 new frames. It used regularized logistic fitting with soft overlap targets, background samples and replay of the old scores. I rejected an early fit that promoted too many background boxes. Selection used equal-weight onboard and broadcast development F1 with limits on broadcast regressions. The final correction applied full weight and a common logit shift of −1.05 before the FUEL safeguard.
- **V4** used 2,422 replay frames plus 488 views, adding motion blur and exposure variation. The extra 927 robot positives were present in the original pilot and skipped by the V2 joint pass. Every fifth unused example within each source by hash went to a 231-frame auxiliary check. These are development data the original pilot had already seen. The new fit gives more weight to low-scoring boxes that overlap a robot. It uses a separate correction per stride. The fitted gains were 1, 1, 0.5 with logit shifts −1.05, −0.35, +0.25.
- Each fitted source group was excluded in turn during selection. The onboard development scores combine those predictions with Jackson. Both runs used the same 151 broadcast validation images. V4 ranked parameters by 65% onboard F1.5, 20% auxiliary F1 and 15% broadcast F1 with checks on missed large robots and broadcast errors. The first grid found 25/85 onboard development robots with 26 extras. Separating the three scales brought that to 29/85 with 21 extras. V2 got 22/85 with 39 extras. V3 selection preceded the final FUEL safeguard. The comparison above scores the actual exported models.

### Reproduce locally

Use the private inputs and the pinned V2 export from [the original experiment](JOINT-DETECTOR.md). Each new folder under data has an approved.json listing image, label, their SHA-256 digests, group, source and split. Labels are normalized YOLO with 0 for FUEL and 1 for robot. A public clone alone has no weights or footage. Use fresh output directories.

```bash
export OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1
PY=.venv-export/bin/python
"$PY" -m scripts.train_mounted --out models/joint-bench/guarded-v3
"$PY" -m scripts.train_recall --out models/joint-bench/scale-v4
"$PY" -m scripts.compare_mounted \
  --model models/joint-bench/guarded-v3/last.onnx \
  --v4 models/joint-bench/scale-v4/last.onnx \
  --extra mounted-south-v4 --extra mounted-blind-v4 --extra mounted-fuel-v4 \
  --output data/joint-v4-final
.venv/bin/python -m scripts.mounted_review data/joint-v4-final
```

Open data/joint-v4-final/review.html locally. Pick a pair, switch drives, check Gains and Losses and use the arrows to move between images. T toggles dashed reference labels. The metric strip covers the whole source. JSON files retain scores, per-frame boxes and candidate coverage. Each model folder contains its ONNX sidecar, the fitted update and selection report.

I rotated inference order with six warmups, ONNX Runtime 1.23.2 CPU with four threads, ONNX 1.19.1, PyTorch 2.8.0, confidence 0.25, per-class NMS 0.45 and one-to-one IoU ≥ 0.50. Median / p95 forward and decode were 14.56 / 15.68 ms for V2, 14.53 / 15.66 for V3 and 14.53 / 15.64 for V4. Treat the timing differences as noise. Camera, preprocessing, grouping, stereo, transport and Jetson runtime are outside this measurement. A 13-frame OpenCV DNN smoke check also matched decoded class lists and preserved FUEL output. Rerunning both fits from the same private inputs and cached training features reproduced byte-identical ONNX exports.

| Export | ONNX SHA-256 |
| --- | --- |
| V2 | `40573a4aa8e6bd45f02a7c94fcdaead8835a49b324968d6e9c0347480422588b` |
| V3 | `2596af88c930b4ae7eb759b5283215936b2e209ed6dd9505aca1cfaa8a6b512d` |
| V4 | `889ca059396827acc912e24b1978be3561f756d24373d623083ecdc06e6bbe3b` |

**Next test.** Collect color footage at our actual camera height and pitch. Include head-on passes, near-edge bumpers, backlit and tall robots, empty rotations, intake occlusion, yellow FUEL beside bumpers and a packed pile. Save undistorted left/right pairs and timestamps. Reserve an entire drive and unseen chassis before training. Measure camera-to-result latency, false obstacle tracks per minute and misses by measured range. Keep stereo obstacle checks independent and stay in passive mode. No deployment or change to robot behavior in this run.
