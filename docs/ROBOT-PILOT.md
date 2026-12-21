# Robot detector • public data pilot

I wanted to see if the detector could pick up a low practice chassis and a tall competition robot in the same run. The big catch is camera angle. A broadcast camera sees the whole field. Our camera will see a lot of bumpers, sometimes filling the frame. We can get a head start with public data, then check it again from the actual mount.

**What this model does** — One color image goes into YOLO26n at 512 pixels. It returns boxes and scores for the single class `0 robot`, either alliance. It has no stereo, speed, field position or motion history. The FUEL model also uses class 0 for a different purpose. Keep these checkpoints separate. Nothing here changes the Jetson, Java code, drive commands or simulation results.

## Where the examples came from

| Source | Use and limits |
| --- | --- |
| [Team Paradox 2102, Parallax det_v5](https://huggingface.co/datasets/TeamParadox/parallax-det-v5) | 1,078 training images from the published training archive plus our two evaluation splits. Selected and remapped robot annotations by FRC Team 2102 under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). Some labels came from older detectors. [Roboflow FRC](https://universe.roboflow.com/2006-sk-abtcw/frc-1a4zk) subset listed MIT. FIRST and event broadcasters retain rights to footage. The card describes noncommercial research and scouting. |
| [Nithilanr, 2024 FRC NoteDetection v1](https://www.kaggle.com/datasets/nithilanr/2024-frc-notedetection-dataset) | 1,080 training images. Kaggle metadata lists MIT. The root YAML conflicts with the files. I checked overlays for both classes and the [related project](https://github.com/rgna120/2024FRCNoteDetectionModel). In these pinned labels class 1 is robot and class 0 includes game pieces. Practice photos, different seasons and some CAD views are mixed together. |
| [RF100-VL 2024-frc](https://huggingface.co/datasets/LibreYOLO/rf100-vl) • [source](https://universe.roboflow.com/rf-100-vl/2024-frc-aanyl-eqitq-7bqgi-hcvu) | Manual diagnostic only. The subset lists MIT. Many original boxes stopped at the bumper. An assistant visually selected 63 images and drew 52 full visible robot boxes across 49 of them. The other 14 are reviewed negatives. One reviewer and repeated scenes limit what we can infer. |

Keep images, labels, contact sheets, training logs and weights private. The dataset labels alone don't settle rights to third-party images. Retain the upstream notices. Review terms before sharing any data or model. The [Ultralytics YOLO26](https://huggingface.co/Ultralytics/YOLO26) initialization is the trusted local `models/yolo26n.pt` (SHA-256 `9b09cc8bf347f0fc8a5f7657480587f25db09b34bf33b0652110fb03a8ad4fef`). Only open trusted local PyTorch checkpoints.

## What went in

| Group | Images | Robot boxes | Selection |
| --- | ---: | ---: | --- |
| Train | 2,158 | 4,520 | 1,080 Kaggle, 278 rf_frc, 265 hz, 250 mv, 205 mine_corner, 80 bumper_offpal |
| Validation | 151 | 573 | All selected views from 2026utwv and 2026hiho |
| Test | 150 | 598 | 2026casnd and 2026txama held for the fixed final checkpoint |

- Both archives contribute only from their training folders. We built fresh splits by event where IDs exist, with 13 event IDs in training. All sources without event IDs stay in train. Both sets map source class 1 to robot class 0. Missing labels on some secondary robots, partial bodies and teacher errors remain possible.
- Sampling is deterministic by filename with budgets per source, match and event. We exclude the Parallax augmentation sets, broadcast frames with over six robot boxes, and Kaggle variants with over two source rows to avoid obvious collages. We favor sparse variants per original stem. These are data selection rules only. Busy scenes are underrepresented. We omit unreviewed frames with no robot labels.
- Within an image we merge repeated boxes above 0.90 IoU. Exact hashes and a 64-bit visual similarity check removed 177 images. The audit found no pair within seven bits across splits. Across archives, 17 normalized stems overlapped and three visually similar pairs remained within seven bits, all in training. Similar footage, teams and nearby frames can still recur. The manual set was at least 14 bits from the pilot.
- Training boxes include 1,754 below 1% image area, 1,477 in the middle and 1,289 at least 15%. 631 were at least 1.35 times as wide as tall and 861 the reverse. Sample overlays show red, blue, black, purple, green and exposed metal, tall lifts and low frames. Image size and aspect ratio can't establish physical robot dimensions.

## Reproduce the desktop experiment

Run from this repository with the existing `.venv-export` (Python 3.12, PyTorch 2.8.0, Ultralytics 8.4.150). Download [the pinned Parallax train archive](https://huggingface.co/datasets/TeamParadox/parallax-det-v5/resolve/8c714133b9509772870fc47fbfbc3a0e481e56f1/train.zip) and Kaggle v1 as `data/robots-probe/train.zip` and `data/robots-probe/kaggle.zip`. Leave them zipped. The preparer checks both SHA-256 digests and refuses to overwrite an existing dataset. Use fresh output names for a new run. Preserve the original splits.

```sh
PY=.venv-export/bin/python
mkdir -p logs
"$PY" scripts/prepare_robot_pilot.py --parallax data/robots-probe/train.zip \
  --notes data/robots-probe/kaggle.zip --output data/robots-public-v1
"$PY" scripts/audit_robot_pilot.py data/robots-public-v1
OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=2 MKL_NUM_THREADS=2 \
  "$PY" -u scripts/train_yolo.py --data data/robots-public-v1/robot.yaml \
  --weights models/yolo26n.pt --epochs 16 --batch 16 --imgsz 512 \
  --device mps --name robot-public-v1 > logs/robot-public-v1.log 2>&1
```

`manifest.json` records the original member, split, event, dimensions, hashes and count. `summary.json` records exclusions. Each YOLO row stores class, center x, center y, width and height normalized to image dimensions. The seed is 1086. Hardware and library differences can change training results.

## Results from the 16-epoch run

Training finished on the Mac GPU in about 36 minutes. Some GPU validation batches hit a non-maximum suppression timeout. This can skip predictions. Avoid ranking checkpoints from those rows. We fixed the selection at epoch 16 before testing and scored `weights/last.pt` separately on two CPU threads.

**Final checkpoint** — YOLO26n, one class, 512 pixels. SHA-256 of the local `data/training/robot-public-v1/weights/last.pt` is `67c29c0c513565918a1a51a99820795d2f5f105a3e2dafd6a705f3d4c55bb0f3`. CPU scoring covered every image without a suppression timeout. I kept the detector separate from the robot controller.

| Event split | Images | Boxes | Precision | Recall | AP50 | AP50–95 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Validation | 151 | 573 | 86.8% | 81.8% | 86.1% | 64.0% |
| Test | 150 | 598 | 83.0% | 78.4% | 84.3% | 59.5% |

These are Ultralytics CPU validation metrics at its selected operating point. AP summarizes the precision-recall curve. The table below uses the same fixed threshold across all views, 0.25 confidence and 0.50 IoU. Each detection can match one remaining robot. Each robot appears once in the size groups and again in the shape groups.

| Image geometry | Test matched | Manual matched |
| --- | ---: | ---: |
| Under 1% of the frame | 179 / 235 | 2 / 2 |
| 1% to under 15% | 321 / 363 | 14 / 18 |
| At least 15% | No examples | 29 / 32 |
| Wide, pixel width at least 1.35 × height | 124 / 134 | 11 / 12 |
| In between | 337 / 406 | 32 / 38 |
| Tall, pixel height at least 1.35 × width | 39 / 58 | 2 / 2 |

At this threshold the test had 500 matches, 98 misses and 149 unmatched predictions. Tall boxes were the weak spot at 67.2% recall, compared with 92.5% for wide ones. The public test doesn't cover close-ups taking at least 15% of the image. The manual sample helps, though the tiny tall and small samples there can't tell us much. We still need low, near-bumper views of multiple chassis and empty-field tests. Treat an unmatched prediction as a false positive relative to these labels. Incomplete annotations can also contribute.

| Checkpoint | Observations |
| --- | --- |
| Epoch 2, CPU validation, all 151 frames | Precision 82.1%, recall 77.8%, AP50 81.6%, AP50–95 52.2% in Ultralytics validation |
| Epoch 1, 63 manually relabeled images | At confidence 0.25 and IoU 0.50, 30 matches, 11 false detections, 22 misses. Two of 14 empty frames triggered. Precision 73.2%, recall 57.7%. |
| Epoch 6, same 63 manually relabeled images | At confidence 0.25 and IoU 0.50, 39 matches, 28 false detections, 13 misses. Three of 14 empty frames triggered. Precision 58.2%, recall 75.0%. |

The final model matched **45 of 52** manually labeled robots, missed 7, and added 25 unmatched boxes. Five of the 14 empty scenes had at least one false detection. Precision was 64.3% and recall 86.5%. Open `data/robot-public-v1-final/review.html` on the training Mac to compare the first and last passes. The dashed outline is the manual box. Use the arrows to check the next frame.

All three manual passes used the same labels. At epoch 6 it picked up nine more robots and added 17 extra boxes. This is a recall gain with a precision cost. A box that overlaps too little can count as both a missed robot and a false detection. The local review is in `data/robot-pilot-progress6/review.html`. Keep it next to the private data so the images load.

The broadcast and manual checks use different checkpoints, datasets and scoring procedures. The manual set is a repeatable diagnostic. It has already been inspected. A passing broadcast score still leaves camera-level detection, tracking, false alarms, latency and stopping distance unverified.

The initial run has a separate local watcher. Check `data/robot-public-v1-final/status.txt`, then `scores.json` and `manual-frames.json` there. On failure see `logs/robot-public-v1-final.log`. The watcher times out after four hours waiting or 15 minutes scoring. A suppression timeout retries that split at batch 1. Further timeouts, incomplete counts, changed data or the wrong checkpoint stop publication. Standby, shut down or process termination can interrupt the run.

For a manual rerun **after training completes** use a new output folder. The full check needs the original private `data/robots-external-v1` with its reviewed labels, manifest, notices and selection notes. Those labels cannot be recovered from the [original archive](https://huggingface.co/datasets/LibreYOLO/rf100-vl/resolve/main/2024-frc.tar) alone. Add `--validation-only` to skip test and manual scoring, including for interim snapshots. Use `--wait-for-pid PID` to queue behind a running trainer.

```sh
.venv-export/bin/python -u scripts/score_robot_run.py \
  --run data/training/robot-public-v1 --pilot data/robots-public-v1 \
  --manual data/robots-external-v1 --output data/robot-public-v1-recheck
```

For the shape and size report, use the CPU results from the previous command. The report uses the same final checkpoint with fixed thresholds. It reads the saved manual predictions and runs the public test at those thresholds. It checks image and label hashes and requires every box to be counted.

```sh
.venv-export/bin/python scripts/robot_box_report.py \
  --run data/training/robot-public-v1 --pilot data/robots-public-v1 \
  --manual data/robots-external-v1 --final data/robot-public-v1-recheck \
  --output data/robot-public-v1-recheck/box-report.json
```

## What I'd do next

Keep the original pilot frozen. There are 74 extra reviewed negatives for a future paired training comparison in the private `data/robot-negatives-v1/train.txt` (27 Parallax equipment/FUEL crops and 47 Kaggle Note scenes). These empty labels only apply to the robot class. Load that explicit file list. The separate project516 review folder stays out. Then [capture from our actual mount](ROBOT-STEREO.md) and reserve entire days and chassis for evaluation. I'd prioritize misses near the bumper and false stops on loose FUEL over another point on broadcast AP.
