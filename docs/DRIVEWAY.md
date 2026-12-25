# World Model Inspector · first driveway session

The first question is simple. Can I predict where a yellow ball will roll when the camera misses it for a few frames? I can test that with the kitbot parked. The color webcam and a measured patch of floor are enough. Keep the robot disabled for this entire experiment. No drivetrain code, OAK, AprilTags or live robot network are required.

[Motion model and synthetic results](https://github.com/Antigro09/FRC-World-Model/blob/main/docs/FUEL_MOTION.md) · [Inspector source](../custom_vision/driveway/inspector.html) · [Separate OAK-D S2 setup](OAK-D-S2.md)

## See it first

From Custom-Vision, with FRC-World-Model next to it and the usual desktop vision environment installed, run

```sh
PYTHONPATH=.:../FRC-World-Model .venv/bin/python -m custom_vision.driveway demo --html build/inspector.html
```

Open [the local Inspector](http://127.0.0.1:16806/) or the exported HTML file. The export works by itself. This 6.4 s demo generates noisy boxes. The actual tracker and ranker process them in timestamp order. No detector runs on the drawing.

- Space plays and pauses. Arrows step. Click a ball, map point or ranking to inspect it. The four horizon buttons recalculate which forecast you're looking at.
- **Detection gap** jumps to 1.60 s. F01 stays on the map while its detection is absent for six frames. Its uncertainty grows and it's excluded from pickup choices. A blank segment after reacquisition means a new velocity fit needs more observations.
- **Pick change** jumps to the first 500 ms estimate where the closer pair outranks the farther three. Straight-line payoff is an advisory comparison. No steering, route validation or automatic collection is connected.
- The camera and map share a timestamp. The speed plot shows the whole recording, with later samples dimmed. The tracker never looks ahead to compute a prediction. The yellow dashed circle marks the leading group, cyan shows the selected motion and estimated error radius, and orange means prediction without a fresh observation.

## Set up before powering the electronics

1. Pick a dry, level patch within a closed area away from traffic. Put a ball stop behind the far marks. Keep the robot stationary and disabled. Don’t span a garage threshold, slope change or two floor materials with one survey.
2. Mount the webcam rigidly, facing forward. Use the same lens, focus, tilt and 1280 × 720 mode throughout. Lock focus if available. If the picture shifts or the mount moves, start a fresh survey. The webcam plane and the OAK stereo calibration are separate.
3. Mark the midpoint between the four swerve modules on the ground as (0,0). Measure from there. X goes forward and Y goes to the robot's left as it faces the lane. Put the **center of one ball** over each tape cross. Nothing needs to sit under the bumper.
4. Put a second camera or phone high and still, seeing all marks even during a webcam occlusion. Aim for 60 FPS or higher. Film a ball on the same measured marks for an independent ball-center reference. A ground-only homography on a low, angled phone can bias the center by parallax.
5. Record the whole setup, camera placement and measurements. Write down the lighting, surface, lens height and pitch. Keep faces and addresses out of portfolio footage.

| Forward from robot center | Left offsets in order | Purpose |
|---|---|---|
| 1.00 m | +0.60, −0.60 m | Fit 1–2 |
| 2.00 m | +0.95, −0.95 m | Fit 3–4 |
| 3.00 m | +0.95, −0.95 m | Fit 5–6 |
| 1.35 m | 0 m | Check 7 |
| 2.25 m | +0.45 m | Check 8 |
| 2.65 m | −0.45 m | Check 9 |

The default tape footprint spans 1.9 m across and reaches 3 m ahead of the robot center. Leave room around it. If the near corners are cropped, shrink the offsets and supply `grid --marks marks.json` with the actual ordered list of [x,y] pairs in meters. Keep the final three inside the other marks. Never move the ball to a different spot while submitting the original numbers.

## Prepare the Jetson when it's available

Use the existing private V8 installation and its TensorRT engine. This separate tool never edits the boot services. It requests one USB color camera explicitly. The existing OAK service remains configured for the OAK. If the webcam is busy or the GPU cannot fit another engine, stop the experiment and check ownership and resources.

On the Mac, from Custom-Vision, the following builds a source-only transfer file. Use a new filename on subsequent runs. Transfer it to a fresh folder under the Jetson user's home directory.

```sh
.venv/bin/python scripts/package_driveway.py build/1086-inspector.tar.gz
```

On the Jetson, after transferring the file to the home folder, run

```sh
cd "$HOME"
tar -xzf 1086-inspector.tar.gz
tool="$HOME/1086-inspector/deploy/jetson/driveway.sh"
ls -l /dev/v4l/by-id/
df -h "$HOME"
```

Set `cam` to the exact by-ID video-index0 path for the intended webcam. Set `day` to a new private folder. The launcher changes directories, so use absolute paths for inputs and outputs. The first command below checks the image without calibration. Add an SSH local port forward for 16806 if viewing from the Mac. The page is loopback-only. Use another port if the demo is still running.

```sh
cam=/dev/v4l/by-id/REPLACE-WITH-WEBCAM-video-index0
day="$HOME/driveway/day01"
"$tool" record --stationary --camera "$cam" --seconds 15 --out "$day/check" --port 16806
"$tool" replay "$day/check"
```

Ctrl+C stops replay. Check the full frame, FUEL boxes and brightness. A blank map is correct before surveying. If USB disconnects, the mode changes, the queue fills or space falls below 512 MiB, the run stops. Check free space again using the actual size of the check clip. Keep plenty of space for 180 s of video and the existing vision services.

```sh
"$tool" grid --camera "$cam" --out "$day/plane.json"
"$tool" record --stationary --camera "$cam" --plane "$day/plane.json" --series --out "$day/rolls"
"$tool" replay "$day/rolls/01-dev"
```

At each survey prompt, place one ball and step away. Enter takes 12 V8 samples. An unstable or clipped box retries the mark. Required check RMS is at most 8 cm and no fit or check error may exceed 12 cm. A wrong camera, reversed axes or degenerate layout stops calibration. The plane only supports individual, fully visible ground balls inside the fit area. A stacked ball, an airborne ball or an unresolved merged box can still produce a bad estimate. Recheck one known distance before collecting data.

## The 18 clips

Press Enter at each prompt. Each recording lasts about 10 s. Start the reference video first. Use a common visible cue such as a flashing light in both views at the start and end. Leave about two seconds before and after the action. Keep the phone recording during webcam misses. Don't hide either camera with your hands.

| Development | Reserved check | Scene |
|---|---|---|
| 01–02 | 13 | Still balls at measured near, middle and far marks |
| 03–04 | 14 | Roll left to right |
| 05–06 | 15 | Roll right to left |
| 07–08 | 16 | Diagonal roll that slows to a stop |
| 09–10 | 17 | Briefly pass behind a panel blocking only the webcam |
| 11–12 | 18 | Separate single and cluster, change their spacing |

Save every attempt and label retries separately. Check 01–12 first. Freeze settings and the evaluation plan before reviewing 13–18. Repeat on another day for stronger evidence. For an individual retry use the record command without `--series`, with a fresh output path. For tomorrow's first session there's no reason to drive the base.

## Files and timing

| File | Contents |
|---|---|
| manifest.json | Source, camera ID, mode, resolution, UTC start, survey, drag prior and optional capture delay |
| frames.mjpg | Concatenated unannotated JPEGs, one per processed frame |
| frames.jsonl | Zero-based frame, byte offset, length, host read time in µs, individual boxes, NT clock and received valid drive rows, cumulative camera skips |
| complete.json | Final count after clean close. Missing indicates an interrupted attempt |

Keep private recordings, calibrations, images and detector binaries outside Git. The video index is authoritative. The requested 30 FPS can vary. Never infer time from frame count. The live preview samples recent frames and drops stale displays. The replay loads the small index and fetches each corresponding JPEG on demand.

Optional `--team 1086` subscribes to `/WorldModel/DriveV1`. It publishes nothing. Disabled robots may have zero drive rows. A stationary recording assumes a fixed base, and available motion samples can invalidate it. A later `--moving --team 1086` recording only computes metric tracks on replay when supplied a measured `--delay-ms` at capture. The recorder uses the NT server clock with the kitbot's FPGA time convention. A moving replay needs two consecutive same-epoch odometry rows bracketing the corrected capture time. A gap, reset, missing clock, simulation flag or missing delay suppresses tracking where the pose is unavailable. A user-supplied delay alone cannot validate synchronization. Measure it on the mounted system before moving experiments.

## Score the camera with independent reference video

Mark the ball center from the phone at the forecast origin plus the selected horizon. Align both cue times and report any residual timing error. Use the webcam JSONL to calculate the origin as (us − first_us) / 1,000,000. Use the one-based Inspector frame number. Write a CSV with one row per preselected time, physical ball and horizon. The example is illustrative.

```csv
frame,forecast_origin_s,ball,track_id,horizon_ms,future_x_m,future_y_m
29,1.120,A,1,160,1.98,-0.10
30,1.160,A,,160,1.99,-0.06
31,1.200,A,wrong,160,2.00,-0.02
```

Use the numeric portion of the matched track ID, blank for a miss, or `wrong` for an identity swap. Include failures. Score 160 ms first and also try 320, 500 and 1000 ms. Use the same rows for each method.

```sh
"$tool" score "$day/rolls/01-dev" "$day/01-reference.csv"
```

The scorer reports requested, missing, incorrect, hidden and scored counts, plus mean, median and p95 error in centimeters for last observed position, short constant velocity and the slowing model. Check crowded scenes separately for count and grouping errors. For the portfolio, pair the physical setup with one real miss, the prediction, its measured error and what you changed. Label synthetic replays clearly. No driveway performance has been measured yet.

## Stationary live preview

With the robot disabled, run `"$tool" preview --camera "$cam"` and forward port 16816 over SSH. Add `--plane "$day/plane.json"` only with a matching survey and unchanged mount. The local page shows V8 detections and refreshes up to about 10 times a second. It stores no video and makes no NetworkTables connection. Stale frames disappear. The preview retries the same camera path after a brief disconnect, up to 20 attempts. Stop with Ctrl+C before surveying or recording. Recordings still stop on camera failure to keep each clip continuous.

### Wide-angle webcam survey

The preview also accepts a fuel-plane-2 file with raw pixel points and a radial
coefficient. For the stationary nine-ball test, take the median detection center
at each visually identified mark over 40 frames. For each candidate k from
-0.300 through 0.500 in steps of 0.001, divide each pixel offset from (640,360)
by 1 − k times its squared length divided by 640², then add the center back.
Fit a homography on marks 1–6 and minimize summed squared metric residuals
on those six alone. Keep marks 7–9 for validation. The standard grid command
still produces version 1. Keep per-camera files private and use --plane for preview.

On the indoor webcam, k = 0.365 reduced three-point check RMS from 17.7 to
5.2 cm (worst check 7.6 cm). This is a single stationary setup with the
diagram distances assumed. Verify new placements before relying on it.
Out-of-bounds centers within two pixels of a surveyed vertex snap to that
vertex in version 2. Other out-of-bounds detections remain excluded.
The mount, lens, crop and resolution must stay fixed. Never reuse for an OAK.

## Matched roll replay

I saved a short, stationary clip, then ran the previous tracker and the new one on the exact same detector boxes. The preview is sampled at about 10 Hz. For new tests use record --stationary so every processed frame is kept. Use one ball per accuracy clip. The yellow outline provides a second image measurement with the same calibration error. Physical accuracy needs the independent phone view. Don't score crossings with the single-ball color reference.

From Custom-Vision, choose a fresh private output directory and point clip at a complete stationary recording. Export only the previous ball tracker from the world model checkout. Both passes use today's camera geometry.

```sh
umask 077
work=$(mktemp -d "$PWD/build/compare.XXXXXX")
clip=/absolute/path/to/recorded-clip
mkdir -p "$work/frozen/frc_world_model"
touch "$work/frozen/frc_world_model/__init__.py"
git -C ../FRC-World-Model show c2a04f7:frc_world_model/fuel_motion.py > "$work/frozen/frc_world_model/fuel_motion.py"
PYTHONPATH="$work/frozen" .venv/bin/python -m custom_vision.driveway.compare "$clip" --freeze "$work/old.json"
PYTHONPATH=../FRC-World-Model .venv/bin/python -m custom_vision.driveway.compare "$clip" --baseline "$work/old.json" --out "$work/compare.html"
open "$work/compare.html"
```

For a saved stationary preview JSONL containing one full /live response per distinct timestamp, pass its path as clip and supply the original --plane file in both commands. The comparison checks a digest of the survey, surface prior, times, frames and detector outputs. The preview uses the original live track to select moving times. A recorder clip uses the frozen baseline. The rule is a single track with at least three hits and speed of at least 0.2 m/s. The color reference needs one unambiguous yellow contour in both bracketing frames, separated by at most 160 ms and 32 cm. It interpolates their positions. Do not interpret an absent measurement as zero error.

Choose 160, 320, 500 or 1000 ms in the Inspector. The orange square is the original forecast, the cyan dot is the new one and the green cross is the later camera observation. The inset zooms in around the cross. Next pair jumps to a frame that both models could forecast. The table reports mean center error over matched pairs only. Coverage includes additional predictions. The Pickups button restores the advisory ranking. All frames are embedded in the HTML, so keep it private.

The 302-frame development clip showed 7.42 → 3.81 cm at 500 ms on 19 pairs. The original full-rate predictions used more observations. Keep their measurements separate. See the [tracker notes](https://github.com/Antigro09/FRC-World-Model/blob/main/docs/FUEL_MOTION.md) for every horizon and the synthetic comparison.

## What the camera boundary means

The dashed contour encloses surveyed ball **centers**. The screen labels excluded detections. Lens distortion bends straight floor lines in a raw image. The tracker tests membership after rectification, then draws that boundary back on the raw camera. A center can be seen in 2D beyond this area without a reliable map position.

To extend a survey, insert new measured perimeter rows before the last three validation rows and save a separate file. Recheck the held-out marks, including a new interior position in the extension. In this room two marks 60 cm forward and 25 cm left/right extended the near boundary. A separate 80 cm centerline check landed 2.7 cm from its intended position. This coverage narrows at the ends. The robot front edge, clipped balls and regions outside the polygon remain unverified.

The next extension used two centers 50 cm forward and 25 cm on either side of the centerline. Both were visible in the final 48 calibration samples. They were mapped together in 36/36 subsequent stationary checks after loading the extended survey. The two estimates were about (49, +27) and (49, −23) cm. These are fit points, so this checks repeatability only. The original three validation positions now give 5.74 cm RMS. Reprojecting the earlier 80 cm center and 3 m center samples gives errors of about 2.9 and 4.0 cm respectively. The right ball is close to the bottom of the image. Detection varied during setup and text on a ball, lighting or framing may affect it.

The 50 cm row slants about 1.7 degrees in the image. That is an apparent image slope, not an independent mount angle measurement. The planar transform handles a fixed tilt. If the bracket or camera moves, repeat the independent checks and recalibrate before using positions. Keep the original recording tied to its own survey.

For this temporary Jetson session the preview launcher is at `~/driveway/room-9/adaptive/1086-inspector/deploy/jetson/driveway.sh` and its survey is `~/driveway/room-9/build/near-50.json`. Both live outside the production service. With the same camera and mount, run the launcher with `preview --camera "$cam" --plane "$HOME/driveway/room-9/build/near-50.json"` when the webcam is free and forward port 16816. No boot service was changed.

## Opposite-direction two-ball replay

I rolled two balls across the screen from opposite sides with the robot disabled. Seeing two boxes after they cross doesn't tell me whether the tracker still knows which is which. I checked the IDs on both sides of each crossing.

Use a complete stationary 20 Hz clip. Watch the recording first and write down the **one-based** frame of closest horizontal overlap for each pass. For this drill the balls need to pass each other without bouncing back or changing direction. This command reproduces the eight excerpts from the private 45.04 s room recording (902 frames). Pick your own frame numbers for a new clip.

```sh
PYTHONPATH=.:../FRC-World-Model .venv/bin/python -m custom_vision.driveway.crossings "$clip" \
  --frames 286 412 482 574 655 722 807 874 --out "$work/Crossings.html" > "$work/report.json"
open "$work/Crossings.html"
```

The Inspector reruns the tracker on the full frame sequence before extracting clips. The numbered buttons start each pass at half speed. The camera panel keeps the original frame number and timestamp. The transport below runs on excerpt time. Use **This pass** to restart and **Pickups** for the usual ranking panel. Keep this HTML private because it embeds camera images.

I treated the ball starting left as the rightmost ball after overlap and vice versa. For each side I checked offsets of 2 through 10 frames (about 100–500 ms) from the marked frame. Scoring uses two separately visible yellow contours at least 60 pixels apart. A center has to be in the calibrated area and within 16 pixels of one direct tracked detection. A prediction within 18 cm of one unambiguous center gets a separate nearby count. It cannot confirm identity. Neither interpolation nor labels are fed back into tracking.

| Pass | Left to right | Right to left | Direct / nearby prediction / missing |
|---|---|---|---|
| 1 | 9, 10 → 12 | 11 retained | 13 / 3 / 17 |
| 2 | 13 retained | 14 → 15, 16 | 18 / 10 / 7 |
| 3 | 18 retained | 19 → 20 | 27 / 7 / 2 |
| 4 | 24 retained | 25 retained | 28 / 5 / 2 |
| 5 | 29 weak | 28 retained | 22 / 9 / 5 |
| 6 | 33 retained | 34, 35 → 35 | 30 / 2 / 2 |
| 7 | 37 → 39 | 38 retained | 17 / 11 / 8 |
| 8 | 40 retained | 41 retained | 33 / 3 / 0 |

Retained means at least two direct sightings of the same ID on each side. 11 of 16 paths passed. Four changed IDs. One had only a single confirming sighting afterward. Both IDs passed on 4, 6 and 8. On pass 6 the right-to-left ball also had a brief earlier ID before the overlap. Passing this check doesn't guarantee unbroken tracking.

Of 281 eligible ball checks, 188 had a direct match, 50 had only a nearby prediction and 43 had neither. These samples overlap and use the same image and survey as the tracker. They don't prove physical identity during an occlusion or predict field reliability. The next useful test would use independently marked balls, a second reference camera and a separate scoring run for collisions. Review missed boxes and reacquisition before extending the coasting timeout.

## Can the detector see the ball while it rolls?

I kept the V8 model on the robot. I tested a small [motion fine-tune](FUEL-MOTION-TRIAL.md) offline after seeing boxes drop during fast rolls. The trial found more moving balls in the same room, but it also picked up more false positives in older footage. The paired Inspector lets you switch detectors without moving the video. Keep the generated page private.

The [three-way replay](TRACK-ASSIST.md) adds Track assist, which uses weak camera evidence to follow a moving ball. Open the local Inspector on crossing 7, frame 809, then switch versions or press **Scores**.

[Comparing both assisted detectors and signed acceleration](FUEL-ASSIST-COMPARISON.md) covers the five-way Inspector, stop estimates and the one-second overshoot check.

## Front edge check

The temporary Jetson preview takes an optional `--touch-arc U V R` for the measured center and radius of a ball touching the middle of the front edge in a 1280 × 720 image. Measure again if the mount or lens changes. The cyan arc follows the visible upper rim of the ball.

1. Keep the base parked and disabled. A ball already touching when the preview starts contributes zero.
2. Move the ball straight out to a gap of about 10 cm. Wait for **Ready for contact**. Three consecutive readings must show both the center and the upper rim clear of the edge.
3. Slide it back along the centerline. The Inspector adds one **optical crossing** after three consecutive contact readings. The total stays fixed while the ball rests there, including through detection losses. After a count the ball must move clear for at least 250 ms before the next approach can count.
4. If a hand hides the outline, the counter remembers a confirmed approach for up to 1.5 s after the last valid center. A missing frame breaks the three-reading streak. A longer loss or camera restart requires a fresh gap. Refreshing the browser leaves the counter running. Restarting the preview process starts a new session.

The `/live` response includes `touch.armed` (approach confirmed), `touch.contact` (stable edge measurement), `touch.latched` (already counted, waiting for release) and `touch.count` (session total). Each return after a confirmed release is a new crossing, even with the same ball. A yellow object can imitate a ball.

After a crossing the stationary Inspector removes tracks within 30 cm of the front contact point from pickup rankings and remembers their IDs for that camera session. This can hide a different ball entering that region. The camera view keeps every detection visible. The fitted arc cannot grant motion.

For the [kitbot rehearsal](https://github.com/Antigro09/FRC-Swerve-Kitbot/blob/main/docs/MONO-TRIAL.md) only, add `--mono-practice` and a surveyed plane to preview. Default preview has no sender. The opt-in sender publishes /Kitbot/Practice/MonoV1 via NT4 for team 1086. Each row starts with a 48-bit survey revision, random session ID and synchronized capture time in microseconds. Remaining triples are track ID, forward meters and left meters at capture. These are direct observations from the fixed camera. Ignore the stationary forecast plot while moving. The robot applies pose history. Missing time synchronization, unprojectable detections, unresolved robot detections, uncertain centers or grouped detections invalidate the packet. The camera does not verify that a lane is clear.

Package with `python scripts/package_driveway.py build/mono-practice.tar.gz` using a fresh output name. Run the extracted deploy/jetson/driveway.sh with preview, --camera and --plane on the installed Jetson. Forward port 16816 over SSH unless overridden. Run `python -m pytest -q tests/test_driveway.py tests/test_nt_clock.py` on the laptop. Keep calibration, recordings, backups and build products local.


### Competing object labels during the rehearsal

V8 sometimes gives one yellow ball two labels. A **50% minimum** applies to published robot detections. In this practice mode the Jetson also inspects private, unconfirmed candidates from 25% to just below 50%. An unresolved object with a 34% score can interrupt RB even though no robot appears on the dashboard. It does not become a robot target. The camera cannot establish that the lane is clear.

A competing label must match one directly observed FUEL center and no other center. Each ball may match only one competing label. The current frame must show an intact yellow disk measuring 12.5–17.5 cm on the survey. A shadow shrinks the yellow part of the ball, so compare the two detector boxes to each other. Their intersection must cover at least 75% of the FUEL box and 65% of the other box. Both dimensions must agree within a ratio of 0.78–1.30 and both centers must agree with the disk. A tight match (FUEL at least 80%, competitor below 35%, IoU at least 80%, centers within 6% of FUEL width) can resolve immediately. Other matches require four consecutive disk observations on the same track, at most 120 ms and 4 cm apart, with the fitted center within 6% of FUEL width. The FUEL score must be at least 50%. Separate objects, confirmed robots, ambiguous or merged balls, and missing evidence for a competing label stop the approach. No old coordinates are sent.

The first disk fit uses hue 12–38, saturation at least 105 and value at least 70 in OpenCV HSV units. A failed roundness fit retries with saturation at least 125 to remove pale adjoining pixels. A failed width-to-height check instead looks for a shadowed lower edge, within four pixels of the measured mask and at least 18% of a box height below the center. Only darker yellow pixels qualify (hue 9–38, saturation at least 88, value 70–135). The shadow check and the extra 9-pixel closing step apply to boxes at least 64 pixels wide. Neither the added edge pixels nor the filled pixels can satisfy the original yellow area check. The retry must pass the original rim, diameter, overlap and center tests. A competing label resolved by this retry requires four observations. Darkening the threshold alone did not help in the initial camera sample.

The Inspector shows the current status. The diagnostic string `/Kitbot/Practice/MonoLastHoldV1` retains the first reason for the last interruption, including short gaps between preview updates. Its fields are the camera session, capture time in controller microseconds (0 if unavailable), and a description, separated by vertical bars. A later good frame does not erase it. Compare its timestamp with the controller log. It has no role in motion control. The team 1086 practice topic `MonoV1` still carries only the original observation array.

### Automatic startup on the practice Jetson

The installed practice-camera.service runs the surveyed single-ball preview as the regular Jetson user. It starts during boot without a Mac login. It waits for the configured USB device to be free, checks the survey hash, and retries after a camera process failure. A missing or changed profile requires manual correction. The preview sends observations to team 1086 and keeps the Inspector on loopback port 16817. It does not enable the robot. The OAK service and world model remain separate.

Use systemctl status practice-camera and journalctl -u practice-camera on the board. With the robot disabled, run sudo systemctl disable --now practice-camera before changing mounts or retiring this webcam. Recheck calibration after moving it. A full battery swap resets both boards. If only the camera restarts, the roboRIO accepts the new session automatically and cancels any active approach. Release RB before requesting another. B deliberately clears practice memory. Verify OriginSet, MONO_HOLD and a positive target distance.

For a new installation on the same desktop layout, install deploy/jetson/practice-camera as /opt/vision/bin/practice-camera and the sibling service file under /etc/systemd/system. The local /etc/default/1086-practice-camera file supplies PRACTICE_CAMERA (absolute by-id path), PRACTICE_PLANE (absolute survey path), PLANE_SHA256 and PREVIEW_ROOT (extracted 1086-inspector path). Use the measured mount and contact arc for this rig only. Run sudo systemctl daemon-reload and sudo systemctl enable --now practice-camera while disabled. The Mac only needs an SSH forward to view the Inspector.

### Why NextForwardM dropped to −1 during an approach

After about 11 cm of travel the target crossed 1.85 m forward. The old Jetson filter instantly tightened its allowed position uncertainty from 9 to 6 cm. At 1.847 m the estimate was 6.09 cm, so even a visible ball produced an empty packet. The roboRIO stopped and reported MONO_LOST. A value of −1 means there is no accepted target.

The limit now increases linearly from 6 cm at 1.35 m to 9 cm at 1.85 m and stays constant outside that interval. This allows more uncertainty in the middle of the approach. The near-stop limit, target freshness and release-to-stop behavior are unchanged.

A projection sweep using the measured camera calibration sampled 1,001 positions from the stopped pose to the 0.95 m stopping distance. The old uncertainty test rejected 143 positions and the new one rejected zero. This checks geometry only. The stationary camera recovered the target after the service restart and disabled B reset. A moving approach still needs separate validation.

### Stationary check after the robot confidence change

At about 1.77 m forward and 0.24 m right, 48 of 73 camera messages contained a valid target before the update. The raw detector sometimes placed a low-scoring robot label over the FUEL box. After both the global reporting change and the disk verification change, 312 of 312 messages contained the same track during a 16-second disabled check. The roboRIO accepted the new Jetson session without B. These samples cover one stationary scene. They do not measure robot recall, obstacle clearance or moving approach reliability.


### Follow-up after moving to 1.63 m

The second label shifted about 6–9 pixels on a ball roughly 78 pixels wide. At this position the box overlap fluctuated around 80% and a previous 85% FUEL score check interrupted confirmation. One disabled sample delivered only 4 of 73 valid readings. With the fitted disk checks above, 293 of 293 messages in a 15-second disabled check contained one target at about 1.626 m forward and 0.180 m right. The Inspector preview is slower than the network stream. Measure continuity from NetworkTables. The real approach and braking still need supervised testing. A separate synthetic 20 Hz test varies both the box offset and confidence while the ball position changes.

### Practice timestamp buffer

The disabled controller log showed some Jetson timestamps a few milliseconds ahead of the robot clock. Positive practice observations now wait until 20 ms after host capture before publication. Processing time counts toward the 20 ms. Empty and invalid results skip the wait. The capture stamp stays unchanged and the 120 ms freshness check still applies. This adds latency to fast positive results and does not correct the underlying clock offset.

### Shadowed ball and the 34% label

At a stationary target about 1.89 m forward and 6.6 cm right, one sample had 73 empty practice packets in a row. Comparing detector boxes directly recovered 1,994 out of 1,994 in a 100-second check. A different 135-second sample still had 19 empty packets among 2,693. Logging interruptions caught a failed roundness check followed by three frames of reconfirmation. That motivated the stricter saturation pass above.

On 9,907 saved frames from rolling, crossing and collision sessions, 1,151 contained a competing candidate in the 25% to below 50% band. The earlier practice code accepted 80 of those frames, the per-ball box comparison accepted 404, and adding the new rim pass accepted 407. These counts describe how often observations got through. They cannot establish labeled recall or clearance to drive. None of the recorded conflicts reached 50%. Separate counterfactual tests changed the other label to 50% or moved its box away from the ball. Both cases blocked all 1,151 packets.

Run the audit offline from the Custom-Vision checkout, with the sibling FRC-World-Model available. Supply complete stationary-camera clips with surveyed planes. No cameras, robot connection, training or motor commands are involved.

```sh
PYTHONPATH=.:../FRC-World-Model .venv/bin/python -m scripts.check_mono_replay \
  data/room-motion/crossing01 data/room-motion/collisions01 data/room-motion/rolls02
```

Counts use the boxes saved with the clip and the stored JPEGs. Many clips omit raw candidates below the reporting threshold, so the audit can only count candidates actually recorded. Use the same clips and calibration in each checkout when comparing revisions. Each 50% or displaced-box check starts with the same history as its recorded frame, including any established lock. The altered inputs never change subsequent observations.

### Disabled validation at the same placement

The robot was stationary. Each network check lasted four minutes and used the same webcam and ball placement. These were consecutive live samples with different lighting and noise realizations, so the counts are observations of this setup rather than paired accuracy scores.

| Camera version | Packets with one ball | Empty packets |
| --- | ---: | ---: |
| Direct box comparison, including initial controller clock sync | 4,715 | 27 |
| Added high-saturation retry for irregular contours | 4,741 | 60 |
| Added local shadow check for the lower edge | 4,801 | 0 |

The middle run had more empty packets. The retained reasons showed 13 aspect-ratio failures and one roundness failure after initial confirmation. That led to measuring the lower edge separately. In the last run the ball was about 1.887 m forward and 0.066 m right. Aim error was roughly −2°. The requested turn remained zero while disabled.

The controller had its own brief interruption during the last run. A 110 ms interval between loop starts coincided with a large log download, followed by automatic reseeding and three MONO_LOST samples while pose history refilled. All camera packets were still present. During a separate 95-second observation at the end of that same run, the controller stayed in MONO_HOLD on 1,640 dashboard reads, with 1,894 valid camera packets. Avoid bulk log transfers while driving. The checks exclude physical turning, braking, moving targets, and obstacle clearance.

## Automatic Teleop video

The old preview kept a single image in memory. I could see exactly when the robot stopped in the logs, but I couldn't go back and see the rejected frame. This update records the frames that failed too.

**Installation scope.** The updated practice camera launcher starts capture automatically when the matching Kitbot MONO_ASSIST program reports enabled Teleop. Both sides need the update. Running the plain preview command alone still saves nothing. The competition image, OAK pipeline, AprilTags and the PCS program are unchanged.

The practice launcher uses the existing camera and sends the ball packet first. There is no second camera process. The recording subscriber checks the attached, enabled Teleop control word and a fresh `/Kitbot/Practice/RecordingV1` heartbeat against the camera's synchronized capture time. The heartbeat holds version 1, FPGA time, enable start time, RB state, applied vx, vy, yaw rate and group bearing error in radians. The last four values are an accepted request and an angle, not measured wheel speeds. Driver Station disable or E-stop ends capture. Auto, test, field management, missing time sync, disconnect and stale permission cannot start a recording. Network propagation can trim frames at the boundaries.

**Check the result.** The Inspector camera line and `/Kitbot/Practice/Video` show recording progress, completion or an error. Look for `saved` and a frame count after disabling. Before cutting power, verify the new clip has `complete.json`. A power loss or camera failure can leave an incomplete clip. The video writer uses bounded queues and refuses to mark an overloaded clip complete. It syncs the pixels and index every 40 frames and on close, and checks for at least 2 GiB free every 25 frames. A storage error can stop recording while the camera still sends observations. No existing clips are automatically removed.

The default directory is `~/driveway/teleop/` on the Jetson. Override it with an absolute `PRACTICE_VIDEO_DIR` in the existing service environment. Each enable gets its own private folder. Preserve the whole folder.

| File | What is in it |
| --- | --- |
| manifest.json | Camera, survey, resolution and clip creation time |
| frames.mjpg | Full 1280 × 720 JPEG sequence at the processed camera cadence, without overlays or audio |
| frames.jsonl | Byte offsets, timestamps, detections, uncertain boxes, camera skips, ball packet, hold reason, control heartbeat and received DriveV1 rows |
| complete.json | Final indexed frame count after a clean close |

Use the server microsecond timestamps and session identity to match the WPILOG. The camera boot and mono packet capture stamp match the robot's MonoInputV1. Align by time within an enable, never by row number. On replay, the line below the camera shows RB, requested speed and turn rate, the latest decision and the camera verdict. The decision preview can lag the command. The raw DriveV1 stream and robot log remain authoritative. The timestamp is a host read time. Until a read delay is measured, replay deliberately leaves motion-compensated map positions unavailable. The video and boxes are still usable. Keep footage private, particularly indoors. Review rejected frames before labeling. The detector's boxes are predictions.

To build the overlay from Custom-Vision, use a fresh output name. The bundle now contains the camera launcher as well as the Python modules. For a later disabled installation, extract to a new folder, update PREVIEW_ROOT to its 1086-inspector directory and replace /opt/vision/bin/practice-camera with the matching launcher. Keep the surveyed camera ID and plane hash. Check the service and recording status before relying on a clip. This source change alone does not update a running board.

```sh
python scripts/package_driveway.py build/teleop-inspector.tar.gz
PYTHONPATH=.:../FRC-World-Model python -m pytest tests/test_teleop_video.py
PYTHONPATH=.:../FRC-World-Model python -m custom_vision.driveway replay "$CLIP"
```

The desktop test uses a real loopback NetworkTables connection and synthetic frames. It checks saved pixels and drive rows, automatic start and stop, separate enables, incomplete clips on network loss, low storage, disabled states and stale timestamps. Jetson write throughput and actual camera latency under load remain unmeasured.
