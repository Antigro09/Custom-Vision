# Which FUEL detections should the tracker trust?

I’d test **Confirmed** next with the robot parked. The fine-tuned detector plus Track assist got the most balls, but it added two false detections on the empty bench. I kept both versions in the Inspector so I could see what each one missed.

## See the two tradeoffs

Open the private `data/room-motion/paired-assist/Inspector.html` on the Mac. It starts at crossing 7, frame 807. Click **V8 + assist** and **Motion + assist**. V8 recovered one ball. The fine-tune recovered both. Click **Next difference** to jump to frame 812. This time V8 got both and the fine-tune missed one. The two runs tracked the same six paths across passes 6–8. A repeated ID on either side of a crossing does not prove physical identity while a ball is hidden.

**Scores** includes the three control clips and the separate catch check. Green camera boxes with a plus sign are recovered observations. Orange predictions get no detection credit. The clips, survey and all HTML exports contain private data and stay off GitHub.

## Same 795 frames, 883 labeled FUEL sightings

| Run | Matched | Extra boxes | Precision | Recall | Fast subset | Both centers at overlap |
|---|---:|---:|---:|---:|---:|---:|
| V8 | 590 | 10 | 98.33% | 66.82% | 11/25 | 2/8 |
| Motion trial | 638 | 12 | 98.15% | 72.25% | 21/25 | 3/8 |
| V8 + assist | 639 | 10 | 98.46% | 72.37% | 24/25 | 6/8 |
| Motion + assist | 658 | 12 | 98.21% | 74.52% | 24/25 | 7/8 |
| Confirmed | 648 | 10 | 98.48% | 73.39% | 24/25 | 6/8 |

The [previous comparison](TRACK-ASSIST.md) explains the labels and matching rules. I kept the split, confidence threshold, overlap test, two original exports and camera inputs fixed. The 795 frames include 54 separated crossing frames, 256 frames before the marked passes, 283 single-ball clip frames and 202 empty bench frames. The fast subset measures pixel motion. The eight close frames use a separate center test and don't enter pooled box precision. One ambiguous overlap was excluded.

- Motion + assist gained 20 matches and lost one relative to V8 + assist. It got 195/263 single-ball sightings and 358/512 in the opening clip. Both extra false alarms were already present in the fine-tuned detector.
- Confirmed gained six on the single-ball clip and three in the opening clip with no losses on those 883 labels. It kept the same ten extra boxes. This small precision change comes from the larger true-positive count.
- I designed confirmation after seeing failures on the bench. I also held out 48 adjacent frames between the sixth and seventh replay windows for a separate check. This covers two slower catches, shadows and partial hand occlusion. V8 + assist and Confirmed matched 75/96. Motion + assist matched 78/96. All three had zero extra boxes. These are correlated observations from one room. I still need an independent session and a different background.

## One neural network, two classes

The model detects **FUEL and robots**. Its 512 × 512 input produces 5,376 proposals with four box values and scores for both classes. Track assist in this experiment applies to FUEL. Robot association remains separate. This test does not measure robot intent.

The motion export already computes the original FUEL score internally. For the offline shared run I exposed that score in memory alongside the final output and used a single network forward pass per image. One pass supplies the two detection variants. Each comparison keeps separate tracking state and sees only earlier measurements. The normal export file stays untouched. A second run with the two original models loaded independently produced the same detection counts, control results and ID scores. Jetson TensorRT timing and support for the extra output still need to be checked.

**Confirmed** keeps V8's original boxes. It can accept an additional fine-tuned box after three consecutive clear detections of the same moving or stationary image track, each at least 0.25, no more than 120 ms apart. A missed frame, uncertain association or recovered box breaks the streak. A box that overlaps a current V8 detection, recovery or robot by more than 0.32 IoU is skipped. Confirmed extras remain advisory and cannot start a map track or directly nominate a pickup.

On the wider check, starting the tracker empty on each of 1,913 unrelated images reproduced the respective parent detections exactly. FUEL precision on 1,693 labeled stills fell from 94.54% to 93.79% with the fine-tune. Robot coordinates and scores were identical, including the robot tracker’s lower-confidence candidates. On 945 robot-labeled images both matched 824 boxes with 266 extra and 458 missed, giving 75.60% precision and 64.27% recall. Those images check detection and startup behavior. They cannot measure the quality of a running track.

## Predicting when the ball stops

The [release-aware follow-up](FUEL-FORECAST.md) compares this signed acceleration baseline with a revised forecast on the same tracks and shows where the change helped or hurt.

Open `data/room-motion/acceleration/Inspector.html`. It uses the original one-ball detector stream so the forecast comparison is independent of detector choice. The replay opens at 1,000 ms. The orange square is the previous prediction, the cyan dot is the new prediction, the green cross is the later image measurement and the purple diamond is the estimated stop. The forward and left coordinates are meters from the surveyed robot center. **Next stop** finds a moving ball with a predicted stop. **Next pair** jumps to another scoreable example.

The old tracker already switched between constant velocity and braking. The [signed estimator](https://github.com/Antigro09/FRC-World-Model/blob/main/docs/FUEL_MOTION.md#signed-acceleration-and-stopping-point-offline-experiment) fits acceleration along the direction of travel. Negative means slowing down, even when rolling to the left. It checks recent velocity and fit uncertainty, allows resistance to change with speed, and stops propagation at zero speed. Positive acceleration can continue at most one additional sample interval, capped at 50 ms. After that it uses the surface estimate. A blank acceleration or stop means there is insufficient support. No later measurement feeds the forecast.

| Horizon | Paired forecasts | Prior mean error | Signed model mean error |
|---|---:|---:|---:|
| 160 ms | 44 | 2.15 cm | 2.09 cm |
| 320 ms | 39 | 3.18 cm | 3.00 cm |
| 500 ms | 35 | 5.15 cm | 4.72 cm |
| 1,000 ms | 28 | 14.50 cm | 13.18 cm |

The single-ball preview had 302 frames around 10 Hz. Both forecasts had a usable pair on 28 of 35 eligible one-second checks. Eleven improved, two got worse and fifteen changed by at most 1 mm. The average signed error went from 8.74 cm short to 6.72 cm short. Averaging only the positive part of each signed error across all 28 pairs gives 2.37 → 2.64 cm. That means the average absolute error improved while predictions past the ball still need work.

For the final visible stop, I took the median center during the last second and used a three-frame median of distances to identify when the ball stayed within 3 cm. The marker ended up 1.78 m forward and 0.05 m right. I compared 14 direct, moving observations from the final approach where both models had a stopping point. Mean stopping-position error went from 6.97 to 6.13 cm. These are 14 predictions of **one stop**. The reference uses yellow contours in the same camera and the same calibration. It is not independent physical ground truth.

On the faster two-ball replay the picture is mixed. Scoring from before a crossing to the opposite side a second later, V8 + assist and Confirmed each had 60 paired forecasts. Mean error changed from 21.83 to 21.98 cm. The average positive part of the along-track error increased from 5.07 to 5.68 cm. Motion + assist had 61 pairs and went from 22.51 to 23.21 cm. This stress check requires two clearly separated image centers at both endpoints and assumes straight-through paths. A catch or collision can invalidate that assumption. I used these clips to diagnose the changes, so these numbers describe development performance.

I left the live predictor alone. Next I want fresh free rolls to a complete stop, with no hands touching the ball, plus a second camera looking down at known marks. I’d score those separately from pushes, collisions and catches.

## Run the comparisons again

Use the existing private camera archive, reviewed labels and frozen exports, with FRC-World-Model next to Custom-Vision. The extra labels are zero-based frames 740–787. Leave out --shared-heads to compare separate model executions. Leave out --acceleration for the previous forecast.

```sh
umask 077
export PYTHONPATH=.:../FRC-World-Model
root=data/room-motion
out=$(mktemp -d "$root/compare.XXXXXX")
cp "$root/paired-assist/"{labels,centers,lead,extra}.json "$out/"
.venv-export/bin/python -m scripts.compare_fuel_motion \
  "$root/crossing01" "$root/analysis" --assist "$out" --shared-heads --acceleration
.venv-export/bin/python -m scripts.check_fuel_replay \
  --candidate "$root/analysis/motion.onnx" --check-cold --output "$out/broad.json"
.venv/bin/python -m scripts.compare_fuel_acceleration "$root/solo.jsonl" \
  --plane "$root/room-9/build/room-plane.json" --out "$out/acceleration"
open "$out/Inspector.html" "$out/acceleration/Inspector.html"
```

The reports are crossings.json, broad.json and acceleration/comparison.json. The experiment does not change the boot configuration, run a camera, publish to NetworkTables or drive the robot.
