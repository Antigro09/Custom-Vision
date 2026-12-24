# FUEL motion trial

I noticed the boxes disappearing when the balls picked up speed, even before they crossed. So I went back to the saved camera frames and ran both detectors on the same pixels.

**Keep V8 on the robot.** The trial found 18 more separated balls in the last three passes. It also added 49 false detections in a wider replay. The biggest remaining problem in the room is when one ball passes directly behind another.

The [follow-up replay](TRACK-ASSIST.md) compares both detectors against V8 with motion-based recovery. It includes the opening clip, single-ball roll and empty bench.

## What changed

I kept V8's shared backbone, box predictions and robot classifier frozen. I fit 64 weights and one bias for the smallest objects. A single extra 1×1 convolution reads the existing stride-8 features. It can raise a FUEL score only if the original is at least 0.025 and below 0.25, and the robot score is below 0.18. That protects weaker robot observations used for tracking. It still takes a 0.25 score to produce a detection. Higher scores can affect which overlapping box wins suppression.

The input was a stationary 20 Hz color webcam clip at 1280 × 720. The trial and V8 both use the same 512 × 512 letterbox transform and the same 5,376 candidate boxes. Each box has four position values, a FUEL score and a robot score. No depth, odometry or future frames go into the detector. The extra filter sees a single frame. It doesn't estimate velocity. The existing tracker handles motion separately.

## How I scored it

I used the first five marked crossings to fit the filter and reserved the last three. The camera, lighting, room and balls were the same. I had already reviewed the original tracking on all eight passes. This was a check on new passes within a session. A different location or camera still needs a fresh test.

- I proposed boxes from the yellow contours and checked them on contact sheets. I used offsets 2–10 frames on each side, giving 90 training frames with 180 boxes and 54 test frames with 108 boxes. Adjacent frames share a lot of information. Each ball appears many times.
- I skipped the three central frames of every crossing for training and box scoring. A single yellow blob can be two balls. I recorded how often the detector output exactly two FUEL boxes on those frames. That count can't confirm localization or identity.
- For training, weak proposals matching a visible ball at IoU ≥ 0.60 were positives. I included hard negatives from the training passes below 0.40 and 642 fully annotated older training images below 0.45. Robot-only labels can't establish that FUEL was absent. I fit a regularized logistic correction with an extra penalty for high scoring negatives.
- For evaluation, confidence was 0.25, classwise suppression IoU was 0.45 and a one-to-one match required IoU ≥ 0.50. The detector scores come before clustering and tracking. A predicted position cannot earn a detection.

| Three reserved passes | V8 | Trial |
|---|---:|---:|
| Separated ball observations matched | 82/108 (75.9%) | 100/108 (92.6%) |
| Frames with both balls matched | 31/54 | 46/54 |
| Extra boxes on scored frames | 0 | 0 |
| Close frames with exactly two boxes | 2/9 | 3/9 |
| Direct sightings on the calibrated map | 80/106 | 98/106 |
| Paths with a repeated ID on both sides | 4/6 | 5/6 |

For the map I started each replay 18 frames before overlap, cleared the previous tracks and replayed 37 frames at their original timestamps. The [crossing check](DRIVEWAY.md) uses a separate center test inside the calibrated area. It requires repeated direct sightings on both sides. IDs can differ from the full recording because that recording kept earlier history and used the Jetson's live outputs. The desktop replay runs ONNX on saved JPEGs.

| Pass | V8 direct sightings | Trial direct sightings | Trial ID result |
|---|---:|---:|---|
| 6 | 30/34 | 33/34 | Both retained |
| 7 | 18/36 | 29/36 | Left-to-right ID still changed |
| 8 | 32/36 | 36/36 | Both retained |

In the Inspector, pause at frame 718 or 803 and switch between **V8** and **Motion trial**. Both examples go from one detection to two. Step through crossing 7 to see the remaining ID change.

## Wider check

The older comparison contains 1,913 images. Only 1,693 have FUEL labels and 945 have robot labels. Some have both. The trial picked up 42 previously missed FUEL labels and lost two. Raw box coordinates and robot scores were identical in all 1,913 paired runs. Decoded robots and the weak candidates used by the robot tracker also matched. Both exports found the same 824 labeled robot instances on 945 robot-labeled images.

| FUEL on labeled images | V8 | Trial |
|---|---:|---:|
| Matches | 5,487 | 5,527 |
| False detections | 317 | 366 |
| Missed labels | 1,235 | 1,195 |
| Precision | 94.54% | 93.79% |
| Recall | 81.63% | 82.22% |
| Empty images with a false detection | 33/625 | 46/625 |

I would next try letting a weak observation support a matching moving track while keeping the original rule for starting a new track. Test on fresh rolls, collisions, empty floor and yellow distractions. Mark the balls differently and use a second view to check identity through overlap. There is no Jetson speed measurement, OAK-D S2 result or driving test for this trial.

## Reproduce locally

Use the private exports and training folders on the Mac with FRC-World-Model beside Custom-Vision. Keep the footage, calibration, review sheets, weights and embedded HTML local. Use a new output directory per run.

```sh
umask 077
export PYTHONPATH=.:../FRC-World-Model
clip=data/room-motion/crossing01
out=build/motion/new-run
.venv-export/bin/python -m scripts.train_fuel_motion "$clip" "$out" \
  --marks 286 412 482 574 655 722 807 874 --fit-passes 5
```

Check the eight review sheets before fitting. Marks use one-based source frame numbers. The label file uses zero-based frame indices. Correct any bad boxes in passes.json before the fit. If a recording has missing balls, a bounce or more objects, this two-ball labeling protocol doesn't apply.

```sh
.venv-export/bin/python -m scripts.train_fuel_motion "$clip" "$out" --fit-reviewed
.venv-export/bin/python -m scripts.compare_fuel_motion "$clip" "$out"
.venv-export/bin/python -m scripts.check_fuel_replay \
  --candidate "$out/motion.onnx" --output "$out/broad.json"
open "$out/Inspector.html"
```

The model metadata links the trained filter to the reviewed split and parent checkpoint. Both reports include the model hashes. The wider replay verifies the frozen index and image hashes and checks raw coordinates, robot scores, decoded robots and lower-confidence robot proposals. Nothing starts a camera, publishes robot observations or changes the boot configuration.
