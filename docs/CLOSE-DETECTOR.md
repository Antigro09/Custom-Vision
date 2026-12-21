# V6 robot and FUEL detector

I'd keep **standard V5** for the next passive Jetson test. V6 finally picked up the red 4415 base in five frames, but it still missed most of them. It also dropped a robot right next to the camera in the new WPI footage. Neither version is reliable enough to be the only obstacle sensor.

[Aggregate counts and model hashes](benchmarks/joint-v6.json) · [V5 baseline and training sources](BALANCED-DETECTOR.md)

## What changed on the same frames?

A robot visible in five frames counts as five appearances. We match each detection to at most one robot and each robot to at most one detection. Precision measures the fraction of detection boxes that matched. Recall measures the fraction of labeled appearances we found.

| Robot footage | V5 found | V6 found | Extra boxes, V5 → V6 | Precision, V5 → V6 | Recall, V5 → V6 |
| --- | ---: | ---: | ---: | ---: | ---: |
| Original 521 onboard frames | 225 / 502 | 230 / 502 | 68 → 67 | 76.8% → 77.4% | 44.8% → 45.8% |
| 14 matches within that replay | 134 / 321 | 137 / 321 | 46 → 42 | 74.4% → 76.5% | 41.7% → 42.7% |
| Bare chassis practice, 46 frames | 0 / 21 | 5 / 21 | 25 → 23 | 0% → 17.9% | 0% → 23.8% |
| Robot with FUEL, 39 frames | 9 / 22 | 12 / 22 | 9 → 8 | 50% → 60% | 40.9% → 54.5% |
| **Held-out 360° views, 70 frames** | **37 / 80** | **34 / 80** | **10 → 15** | **78.7% → 69.4%** | **46.3% → 42.5%** |

**How to read the results.** We used the historical replay to adjust V6 after two early exports found only 220 and 217 robots. Its results describe tuning progress. We froze the revised export before running it on the 70 new camera views. Those came from a different camera on two matches represented in the historical replay. This is a small test of a camera change. A new event with our actual stereo rig would be a stronger test.

- On the original replay V6 recovered 10 appearances and lost five. The number of empty frames with a robot alarm went from three to four out of 186.
- For robots covering at least 15% of the image, V5 found 13 of 44 and V6 found 17. On the new camera the counts went from three of eight to two. Image area is a rough proxy for closeness. We did not measure distance. The 156 tall appearances (height at least 1.35 times width) in the original replay went from 56 to 58 matches.
- WPI SF1 improved from 14 to 15 out of 37. WPI SF7 dropped from 23 to 19 out of 43. Two lost boxes still covered part of the labeled robot, with overlap falling from 0.553 to 0.469 and 0.505 to 0.467. The other two had no matching detection left. In the rear view at index 46, V5 saw the robot cut off by the right edge at 0.273 confidence. V6 missed it.
- The low chassis labels come from one practice clip. On some frames the box included a workbench behind the bumper. V6 still drew 23 extra boxes. On wide broadcast footage it also made eight more false boxes while finding four more robots.

## Did FUEL move?

Every raw box coordinate and FUEL score matched V5 exactly on all 1,913 original and panoramic inputs. Decoded FUEL boxes and confidence values matched as well. The new 360° views are labeled for robots only. The accuracy number comes from the same 1,053 color practice frames with 5,901 labeled balls. Both models matched 4,857, missed 1,044 and drew 273 extras, giving **94.7% precision and 82.3% recall**. Only 85 of those frames have robot labels. The rest never count as empty robot scenes.

Desktop ONNX Runtime took 21.22 ms median / 24.64 ms p95 for V5 and 21.39 / 24.76 ms for V6 across the historical replay. We alternated the execution order with four CPU threads and other work running. Timings cover model execution and decoding. Capture, input preparation, grouping, tracking, stereo and network latency are outside those measurements. Jetson TensorRT timing and agreement still need a hardware run.

## App and motion checks

The app's OpenCV pipeline matched the ONNX Runtime reference on all 1,913 inputs with grouping off and again with grouping on. We allowed 0.1 pixel box error and 0.001 score error across backends and required identical cluster sizes. On the historical replay, 6,142 FUEL boxes became 3,618 outputs, including 768 clusters.

Each entry below is **matched robots / extra boxes**. We applied each change to the padded 512-pixel image. These are artificial sensitivity checks. A real turn also changes perspective and exposure.

| Condition | Historical onboard V5 | Historical onboard V6 | New camera V5 | New camera V6 |
| --- | ---: | ---: | ---: | ---: |
| Original | 225 / 68 | 230 / 67 | 37 / 10 | 34 / 15 |
| 60% brightness | 218 / 90 | 221 / 94 | 36 / 14 | 33 / 18 |
| 3 px horizontal blur | 178 / 59 | 188 / 59 | 32 / 8 | 29 / 9 |
| 7 px horizontal blur | 80 / 24 | 80 / 25 | 18 / 5 | 15 / 7 |

Both versions had identical box geometry and FUEL results to each other across 2,028 additional paired checks, including the 85 mixed practice frames per condition. Changing the lighting or blur can still affect both models. No Jetson settings or release images changed.

## How V6 works

```mermaid
flowchart LR
    A[One RGB image] --> B[512 × 512 padded input]
    B --> C[Frozen joint backbone]
    C --> D[Box geometry and FUEL]
    C --> E[Robot scores at strides 8, 16 and 32]
    E --> F[Calibrated robot score]
    D --> G[Protect FUEL candidates]
    F --> G
    G --> H[5376 candidates × 6 values]
    H --> I[Class selection and overlap suppression]
    I --> J[Robots and optional FUEL clusters]
```

The model emits center x, center y, width, height, FUEL score and robot score. Both versions use 0.25 confidence, per-class suppression at 0.45 and a match threshold of 0.50 IoU. At an original FUEL score of at least 0.25 the guard preserves the original competition between the classes. We only checked parity at this operating point.

We trained 48-unit robot classifiers for the 16 and 32 pixel strides for 680 updates each. The existing V5 classifiers supply 62% and 75% of those two robot logits. The small grid step of eight pixels keeps the original V5 classifier. The medium grid gives a soft boost to boxes wider than twice their height. The other grids use the original robot projection for a bounded correction. We removed a blanket penalty on smaller boxes after it cost nine matches on the medium grid alone.

The exporter folds these terms into the existing pair of 1 × 1 convolutions per scale. V6 is a single 9,990,740-byte ONNX with the same output shape and class order as V5. There is no extra inference pass, frame-specific threshold, crop at runtime or new ball count limit.

## Footage and review

| Source | Use |
| --- | --- |
| [2024 note archive](https://www.kaggle.com/datasets/nithilanr/2024-frc-notedetection-dataset) | 33 extra training images, including close onboard passes and practice footage. Some are from the same sources used by V5. |
| [Boomermath practice archive](https://drive.google.com/file/d/1T-vliswXpQIomMncb-S1MTWgJmATIHmB/view) | 59 extra training images with exposed drivetrains, bumper-only views and backgrounds with balls. An additional 18 from a different clip in the same room were used for development. |
| [Team 190 archive on Hugging Face](https://huggingface.co/datasets/wt200999/apriltag-dataset/tree/527979f5ee524ea769cf1d15a948fa19d389129c) | 90 WPI panoramic frames retrieved, 70 distinct source frames labeled for evaluation. One rectilinear view per selected time step with 105° horizontal field of view, 8° down and varying yaw. We checked each projection against the original file. |

We hand-labeled 77 robot boxes on 92 additional training images. Twenty-three had no robot. The practice archive includes floor-level and handheld views. We only count confirmed onboard footage as onboard testing. The evaluation clip IMG_6345 was excluded from fitting. Other practice footage includes similar robots. Manual annotations can be uncertain, especially on partly hidden or distant robots.

The final fit uses 9,640 existing training views, 1,104 views from the 92 additional originals and 575 synthetic composites. Each composite uses a cutout from one of eight reviewed training images on a robot-free training background. The 11,319 training views include augmentation. The 103 development views, 93 enlarged crops, 18 practice development frames and 70 panoramic views were excluded from fitting. A perceptual hash screen checked the new splits including mirrored inputs against 5,446 earlier image paths. It cannot rule out related scenes.

## Replaying locally

The reviewed manifests, source frames, feature caches, model weights and interactive viewer stay on the training Mac. Only code, aggregate results and documentation go to GitHub. The commands assume those private inputs are available, including the pinned standard V5 release and caches. Run from Custom-Vision. Training and comparison refuse to overwrite existing output folders.

```sh
py=.venv-export/bin/python
export OMP_NUM_THREADS=2 VECLIB_MAXIMUM_THREADS=1 OPENBLAS_NUM_THREADS=1
"$py" -m scripts.close_audit data/v6-lab/raw
"$py" -m scripts.close_data
"$py" -m scripts.close_patches
"$py" -m scripts.train_close
"$py" -m scripts.compare_close
"$py" -m scripts.compare_close --panorama
"$py" -m scripts.compare_close --stress
for folder in data/joint-v6-final data/joint-v6-360
do
  model=models/joint-bench/close-v6-final/last.onnx
  "$py" -m scripts.check_joint_runtime "$folder" "$model" --version v6
  "$py" -m scripts.check_joint_runtime "$folder" "$model" --version v6 --group-fuel
done
"$py" -m scripts.close_report
"$py" -m scripts.close_viewer
open data/joint-v6-final/index.html
```

The viewer uses green for matches, dashed yellow for missed labels and red for extra detections. Select **Recovered onboard** and frame 7 for the close pass. Compare **Bare chassis** frame 26 and **New 360° views** frame 47 for a gain and a loss. The viewer uses one-based frame numbers. JSON indices start at zero.

## Next robot session

Record the left image from the actual mount with its capture timestamp, resolution, exposure and matched right image. Keep a full drive from another location untouched for testing. Record passes from both sides until the robot leaves the frame, then do the same with a low swerve base and a tall robot. Include empty runs past workbenches, field structures and yellow balls. Label the visible robot extent even when only part fits in the frame. Mark an unclear frame for review instead of assuming it's empty. Compare missed close passes and false obstacles per drive before enabling any motion.
