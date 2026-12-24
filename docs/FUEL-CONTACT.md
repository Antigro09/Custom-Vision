# What happens when two FUEL balls hit?

Start in the private Inspector at `data/room-motion/contacts/review/check.html`. Leave it on **320 ms**, pass 6, frame 2142. F03 is still sitting there. F04 is coming in from the left. The release model leaves F03 in place. The [contact tracker](https://github.com/Antigro09/FRC-World-Model/blob/main/docs/FUEL_MOTION.md#forecasting-two-balls-that-collide) expects the hit in 208 ms and moves F03 in the forecast. On this example, the error drops from 17.6 to 2.7 cm.

Press **Space** to play at quarter speed and the arrow keys to step through the overlap. Orange shows the [previous release model](FUEL-FORECAST.md), cyan shows the new forecast, the yellow ring marks expected contact and the green cross is a later camera observation. The speed plot compares both estimates. **Next contact** visits predictions, including repeated warnings for the same hit. **Next worse** shows frames where the new version lost. Try **Next pass** to switch events or open `free-check.html` for ordinary rolls.

## What changed

I kept the V8 boxes frozen. Both models get the same timestamps and floor projection. The revision estimates how quickly balls slow down on this surface, predicts the first contact between approaching balls and uses the outgoing velocities to find them again after a short overlap. When the balls separate, fresh observations take over. The experiment runs offline with a stationary robot. It never sends a command or publishes to NetworkTables.

## Results from four separate check collisions

Mean distance to a later observed center, in centimeters. A pair means both estimates could be scored for the same ball at the same instant. Nearby frames are correlated.

| Ahead | Paired forecasts | Current | Revised |
|---|---:|---:|---:|
| 160 ms | 76 | 7.51 | 3.73 |
| 320 ms | 62 | 16.52 | 8.32 |
| 500 ms | 44 | 32.07 | 16.64 |
| 1000 ms | 12 | 62.73 | 41.16 |

- At 320 ms, 40 improved, 3 got worse and 19 were within 0.1 cm. All four events improved on average. Of those 62 predictions, 27 started **before** the marked hit. Their error went from 17.77 to 8.09 cm. The 35 starting at or after the hit went from 15.57 to 8.50 cm.
- The model warned before 3 of 4 marked impacts. Pass 5 had too little visible approach. Eight earlier crossing passes had zero contact alerts. Late alerts, including a possible second event in pass 6, are listed separately in the JSON. These counts do not measure precision over the whole recording.
- Mean post-impact **velocity vector** error went from 0.203 to 0.125 m/s over 32 samples. Pass 6 accounts for much of that change. Both trackers kept the same ID through all six assessable paths. Two paths lacked sufficient observations. This cannot prove identity while both centers are hidden.
- As a cross-check I used centers of isolated yellow shapes within 15 pixels of the reference on both later frames. The 18 qualifying 320 ms pairs went from 12.11 to 6.58 cm. Both methods share camera calibration and can share errors.
- On three separate free rolls, mean error at 1 s went from 8.10 to 6.05 cm (30 pairs). At 320 ms it went from 2.25 to 1.96 cm, but mean overshoot rose from 0.21 to 0.41 cm. This tests the effect of the acceleration estimate on travel, not direct acceleration accuracy.
- On the four **development** collisions, IDs held on 5 of 6 paths before and 6 of 6 after. Error at 320 ms fell from 18.59 to 11.91 cm, but 1 s got worse, 60.33 to 62.12 cm (14 pairs). Pass 4 velocity error rose from 0.153 to 0.305 m/s on two samples.

These are selected excerpts from the same indoor session, with camera-derived references. The long horizon has few usable examples. Keep this experimental until there are independent runs on another surface, more glancing hits and complete occlusions, and a moving-camera test with synchronized robot pose.

## Reproduce privately

Use sibling checkouts of Custom-Vision and FRC-World-Model (7e36827 or later). Keep the recordings, marks, calibration and self-contained Inspector pages local. The HTML embeds camera frames.

```sh
umask 077
export PYTHONPATH=.:../FRC-World-Model
r=data/room-motion
.venv/bin/python -m scripts.compare_fuel_contacts "$r" "$r/contacts/events.json" \
  "$r/contacts/review-$(date +%s)" --crossings "$r/analysis/passes.json"
```

The two stationary recordings are `rolls02` and `collisions01`. The optional crossing control uses `crossing01` with one-based pass marks. Add `--dev` for development metrics only. The full command writes four Inspector pages and `comparison.json` with timing, motion scores and per-event details. Use a new output folder each run.

The private events file is a JSON array of rows shaped like `[split, recording, mark, paths]`. The mark is the zero-based impact frame or free-roll midpoint. Each collision has two paths, each a list of manually selected `[frame, pixel_x, pixel_y]` anchors in time order. A free roll uses an empty paths list. Use disjoint 55-frame windows from mark −32 through +22 at 20 Hz. Passes 1–4 are dev, 5–8 check, 9–11 free-dev and 12–14 free-check. Only free-dev fits the room resistance. Each window starts with empty tracks.

Both models run before path labels are applied. Pair by current detection index even if track IDs differ. Require one projected center within 24 pixels of each interpolated reference, and reject ambiguous centers. Score from five frames before through eight after the mark. Later observations must bracket the requested horizon with a gap of at most 80 ms and displacement at most 32 cm. For free rolls require one valid center, three track samples and baseline speed of at least 0.2 m/s.

Velocity references use the difference between centers two frames on either side of a sample, divided by actual elapsed time, at offsets +3 through +8. ID continuity requires two or more matched observations per side at offsets 2–8 and the same ID throughout. An early warning counts once per event when a forecast in the five preceding frames puts impact within 100 ms of the mark.
