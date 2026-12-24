# Keeping a FUEL track through blur and overlap

At frame 809, I can see two balls. Both V8 and the [fine-tuned Motion trial](FUEL-MOTION-TRIAL.md) give me one FUEL box. V8 still has a weak response on the other ball, about 0.044. It’s right where the moving track expects it. I used that evidence to update the old track and left the threshold for finding new balls at 0.25.

**My pick for the next parked-camera test is V8 with Track assist.** It recovered 49 missed ball sightings in the scored clips with the same number of extra boxes as V8. It still missed 244 of 883 labeled sightings. The biggest remaining gap is finding a ball before it has a good track.

The [next comparison](FUEL-ASSIST-COMPARISON.md) includes both detectors with Track assist, a three-sighting confirmation rule and signed acceleration. The current replay tool includes the additional variants.

## See the difference

Open the local `data/room-motion/track-assist/Inspector.html`. The file contains room footage. Keep it private.

1. The replay starts on crossing 7, frame 809, two frames after the center of the crossing. Switch between **V8**, **Motion trial** and **Track assist**. The frame stays fixed. On the map, the left-to-right path changes IDs in both earlier versions. Track assist keeps F04.
2. Step back to frame 807 with the left arrow. Track assist has evidence for just one ball there. A green **+** marks a recovered camera box. An orange prediction has no new measurement. Step forward to see both tracks regain camera support.
3. Click **Next recovery** to see another weak box or **This pass** to replay the crossing. **Scores** compares all three versions. The camera and map replay the three marked crossings. The opening clip, single-ball clip and empty bench contribute scores only.

## What I measured

Same saved 1280 × 720 webcam frames, same timestamps, same 512 × 512 input. I ran both frozen ONNX files on the Mac. Track assist reuses the V8 result. No model weights changed. The robot stayed offline.

| Crossings 6–8 | V8 | Motion trial | V8 + Track assist |
|---|---:|---:|---:|
| Separated ball boxes matched | 82/108 | 100/108 | 106/108 |
| Separated frames with both balls | 31/54 | 46/54 | 52/54 |
| Fast subset matched | 11/25 | 21/25 | 24/25 |
| Both centers located near overlap | 2/8 | 3/8 | 6/8 |
| Direct map observations | 80/106 | 98/106 | 104/106 |
| Paths retaining an ID across the crossing | 4/6 | 5/6 | 6/6 |
| Extra FUEL boxes, separated / near overlap | 0 / 0 | 0 / 0 | 0 / 0 |

I replayed 37 frames per crossing, clearing tracks between passes. Each pass has 18 labeled frames from 2 through 10 frames on either side. The fast subset moved at least 25 pixels between adjacent labeled frames on the same side. This measures image motion. I didn't independently measure exposure blur.

I checked the three central frames separately. Eight had two distinguishable marked centers at least 32 pixels apart. A detection had to land strictly within 16 pixels of its mark. One frame was too ambiguous to score. Both centers matched in six of eight scorable frames. The extra two frames with partial evidence still matter.

The [map review](DRIVEWAY.md) checks observations inside the survey. It requires at least two direct observations with the same ID on each side of a crossing. It assumes the balls keep moving through one another’s paths. Predictions get no detection credit. Even a retained ID can have a gap, and two identical balls can swap identities while hidden. A collision needs an independent reference.

## Did precision hold up?

| Camera check | V8 | Motion trial | V8 + Track assist |
|---|---:|---:|---:|
| Opening clip, found / labeled | 343/512 | 351/512 | 351/512 |
| Opening clip, frames with both | 129/256 | 136/256 | 130/256 |
| Single-ball clip, found / labeled | 165/263 | 187/263 | 182/263 |
| Single-ball clip, extra boxes | 2 | 2 | 2 |
| Empty bench, extra boxes | 8 | 10 | 8 |
| Empty bench, frames with alarms | 5/202 | 7/202 | 5/202 |
| All 795 box-scored frames, matches / extra boxes | 590 / 10 | 638 / 12 | 639 / 10 |
| Pooled FUEL box precision | 98.33% | 98.15% | 98.46% |
| Pooled FUEL box recall | 66.82% | 72.25% | 72.37% |

On the opening clip the fine-tune saw both balls together six more times than Track assist. It also found five more single-ball sightings. A weak detection by itself can't start a new assisted track. That costs recall when a ball first appears or stays still.

- The 795 frames are 54 separated crossing frames, 256 opening frames, 283 single-ball clip frames (including 20 empty) and 202 empty bench frames. The opening clip had no extra boxes in any run. The single-ball clip excluded 19 unclear frames. The opening clip excluded 10. Excluded frames still pass through the tracker in time order. The overlap center check is separate.
- Boxes match one-to-one at IoU ≥ 0.50 in descending score order. Precision is matches divided by all reported FUEL boxes. Recall is matches divided by labeled sightings. No predicted box earns a match. These are correlated frame counts, not 883 independent trials.
- The fine-tune used crossings 1–5. I used 6–8 and the bench clip to debug Track assist, so those are development results for the tracker. A first version kept five paths and added one bench false alarm. Requiring three earlier centers and allowing longer support during consistent motion helped. On the original five development passes, Track assist had one extra box under the matching rule, compared with zero for V8. That result is outside the table.
- I kept the opening 266 frames out of tracker tuning. They precede every marked window in the same recording. This is a small check on different frames in the same room. The precision difference is too small to claim a general improvement.
- The wider replay has 1,913 unrelated images. With no previous track, Track assist gave the same boxes, classes and scores as V8 in all 1,913. On the 1,693 images labeled for FUEL, V8 had 94.54% precision and the trial had 93.79%. The test checks startup behavior only. It can't establish how often an existing track drifts onto other objects in a game.

## How it works

1. [TrackAssist](../custom_vision/driveway/assist.py) reads V8’s normal boxes and its unused FUEL proposals from the same inference. Weak scores range from 0.04 up to 0.25 exclusive. The robot score on that proposal must be below 0.18 and below FUEL. Robot outputs stay intact. No second network runs for the recovery.
2. Only strong single balls can start a track. Fit velocity over up to 230 ms of recent camera centers. Match strong boxes first, using position and size. If a shared box fits two tracks almost equally well, let both paths continue briefly without fitting that center to either one.
3. A weak box can help estimate early motion internally. Showing one requires three earlier centers, compatible motion, recent strong evidence and a current image measurement. Weak support expires within 0.2–0.9 seconds of the last strong hit, depending on the evidence. A gap without any camera evidence expires the ID after at most 0.30 seconds.
4. [AssistedScene](../custom_vision/driveway/assisted_scene.py) projects accepted centers onto the measured floor. Recovered observations carry 40% more position uncertainty up to the estimator limit. They can only update an existing map track. Only current strong observations enter the pickup ranking.

This is a fixed-camera experiment. Pixel motion includes the robot’s own motion once it drives. Before integrating on the Jetson, test fresh passes with marked balls, an overhead reference, collisions, yellow distractions and an empty floor after a fast exit. Then check camera motion compensation, OAK depth alignment and Jetson latency. There is no change to the live camera, NetworkTables, driving code or startup settings.

## Replay privately on the Mac

Use the [previous trial’s exports](FUEL-MOTION-TRIAL.md) and the sibling FRC-World-Model checkout. The three annotation files use zero-based frame indices. In centers.json a value is a pair of image centers or null. In labels.json (grouped by solo and bench01) and lead.json a value is an array of pixel boxes [left, top, right, bottom]. An empty array means confirmed empty and null means unscored. Labels only enter scoring.

```sh
umask 077
export PYTHONPATH=.:../FRC-World-Model
root=data/room-motion
out=$(mktemp -d "$root/recheck.XXXXXX")
cp "$root/track-assist/"{centers,labels,lead}.json "$out/"
.venv-export/bin/python -m scripts.compare_fuel_motion \
  "$root/crossing01" "$root/analysis" --assist "$out"
.venv-export/bin/python -m scripts.check_fuel_replay \
  --candidate "$root/analysis/motion.onnx" --output "$out/broad.json" --check-cold
.venv/bin/python -m pytest -q tests/test_track_assist.py
open "$out/Inspector.html"
```

The reports are crossings.json and broad.json. Each replay writes new files. Keep recordings, room images, calibration, annotations, embedded replays and model exports off GitHub.
