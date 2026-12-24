# What happens right after the push?

For the newer two-ball impact test, see [collision predictions and Inspector replay](FUEL-CONTACT.md).

Open the private `data/room-motion/forecast-v2/Inspector.html` and leave the horizon at **1000 ms**. Start on pass 8, frame 866, ball F02. The camera still sees both balls. The old fit estimates +1.09 m/s², even though the faster part of the roll has leveled out. The revision treats this as a likely release and uses an estimated −0.45 m/s². The error drops from 25.4 to 15.6 cm on that frame.

- The orange square is the previous signed acceleration forecast. The cyan dot is the revision. The green cross is the later observed center. The purple diamond estimates where the ball will stop.
- Select F01 or F02 in **Motion** or click a ball on the map. Each ball has its own predictions. **Next pair** moves to the next scored ball and time. **Next worse** cycles through the losses. **Next pass** moves to a new excerpt. IDs start over between passes.
- The signed distance along travel is positive when the forecast goes too far and negative when it stops short. Mean overshoot averages the positive part over **all** pairs. Position error also includes sideways misses. A blank reference means the comparison could not be scored.
- **Next stop** in `Solo.html` visits forecasts of the one verified stop. In the crossings it shows estimated stops. The crossing clips end too early to score those stops.

## What changed

I used the same detector outputs and the same tracks for both forecasts. The [world model](https://github.com/Antigro09/FRC-World-Model/blob/main/docs/FUEL_MOTION.md#separating-the-push-from-the-roll) uses the time between observations to estimate motion along each path. A slow start can make the early estimate too slow. Later, the same slow samples can make the curve bend upward too long. I check the last few positions for a push, then compare speed changes in three sections of the track. Once the speed levels out, the forecast can switch to rolling resistance. The Inspector marks an assumed deceleration as **Est. accel**. Measured braking keeps the earlier fit. Neither forecast feeds its answer back into the tracker.

## Same two-ball comparison

These are the original three opposite-direction passes, 6–8, with the [Confirmed detector](FUEL-ASSIST-COMPARISON.md). I used these passes for development. The replay reproduced the archived timestamps, detector observations, track IDs and previous forecasts for all 111 frames. The table shows means in centimeters.

| Ahead | Pairs | Current error | Revised error | Current overshoot | Revised overshoot |
|---|---:|---:|---:|---:|---:|
| 160 ms | 116 | 3.06 | 2.64 | 1.01 | 0.87 |
| 320 ms | 96 | 5.31 | 4.30 | 1.44 | 1.27 |
| 500 ms | 79 | 8.90 | 6.81 | 3.13 | 2.22 |
| 1,000 ms | 60 | 21.98 | 14.79 | 5.68 | 2.96 |

At one second, 34 forecasts improved, four got worse and 22 were within 1 mm of each other. The median error fell from 17.32 to 12.51 cm. Average shortfall fell from 13.31 to 7.79 cm. The nine forecasts previously classified as accelerating had the clearest overshoot change, from 12.85 to 2.53 cm.

**Where it failed.** On pass 6 the mean overshoot rose from 6.36 to 6.70 cm. The four worse forecasts occur at source frames 719, 796, 797 and 864. At frame 864 the previous prediction was already within 2.2 cm and the revision missed by 17.0 cm. The largest remaining error was 58.4 cm very early in a push on frame 792. A faster estimate cannot fix a bad direction or predict a future catch.

| One second ahead, passes 6–8 | Pairs | Current error cm | Revised error cm |
|---|---:|---:|---:|
| V8 + assist | 60 | 21.98 | 14.79 |
| Motion + assist | 61 | 23.21 | 16.46 |
| Confirmed | 60 | 21.98 | 14.79 |

The same detector supplies both sides within a row. Counts differ between rows. These results measure position forecasts, not detection precision or recall.

## Checks outside the main comparison

I set passes 4–5 aside while developing the motion rules, then scored them after freezing the predictor. Open `Extra.html`. At one second the mean error went from 17.01 to 14.78 cm over 36 pairs. Mean overshoot rose from zero to 0.245 cm. At 160 and 320 ms the mean errors rose about 0.02 cm. These two passes came from the same room and were used in the earlier detector fit. They are a check on the motion change, with no independent camera or surface. Passes 1–3 were also used for development and are reported separately in the JSON.

On the solo preview, the mean one-second error went from 13.18 to 12.11 cm on 28 paired forecasts out of 35 eligible. Mean overshoot went from 2.64 to 2.81 cm. The 14 estimates of **one final stop** were unchanged at 6.13 cm mean error. The simulator also showed a small loss on constant-speed glides. I'd keep the release logic in replay until we get fresh continuous two-ball rolls, including starts, glides, full stops and a second camera or measured floor marks for independent reference.

## Scoring and reproduction

Score after replay. At one second, match a direct observation before overlap to the opposite image side after overlap, assuming the balls pass straight through. Require at least three samples, prior speed ≥0.2 m/s, one origin within 16 pixels, two separate yellow centers at least 60 pixels apart at each reference frame, valid survey coverage and two target frames no more than 80 ms or 32 cm apart. Interpolate to the requested time. At shorter horizons allow both references to remain on the same side too. Skip ambiguous endpoints and the immediate overlap. A crossing pair requires a matched origin. Adjacent frames overlap in time and share the same camera calibration. The means describe this recording, and 60 pairs do not represent 60 separate throws.

Use the private eight-pass recording, detector exports, solo preview and survey. Put FRC-World-Model next to Custom-Vision. Run from Custom-Vision with a new output directory.

```sh
umask 077
export PYTHONPATH=.:../FRC-World-Model
root=data/room-motion
out="$root/forecast-$(date +%Y%m%d-%H%M%S)"
.venv-export/bin/python -m scripts.compare_fuel_forecasts "$root" "$out"
open "$out/Inspector.html"
```

The output also includes `Extra.html`, `Solo.html` and `comparison.json`. For the simulator results and test command, see [the synthetic check](https://github.com/Antigro09/FRC-World-Model/blob/main/docs/FUEL_MOTION.md#synthetic-check-after-freezing-the-change). Keep all exports private. The HTML embeds the camera images. This experiment leaves live vision, NetworkTables and robot control unchanged.
