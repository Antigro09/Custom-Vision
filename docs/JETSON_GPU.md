# V8 on the Jetson at 30 FPS

[Measured results](benchmarks/jetson-v8-gpu.json) · [Original replay and setup](OCCLUSION.md)

The GPU was slowing down between Brio frames. Our existing CUDA kernel already does resize, padding, channel conversion and normalization in one pass. On a warm 1020 MHz run the kernel took 0.077 ms median for 1280 × 720. Copying to pinned memory took 0.406 ms and the whole CUDA graph including packing took 2.76 ms. Those are separate microbenchmarks with synthetic pixels. The live dashboard measurement includes staging, the graph, output transfer and synchronization.

We kept the FP16 V8 engine, 512 × 512 network input, thresholds, grouping and tracker fixed. The test used a single Brio 101 at 720p, Chromium open and NT off on an Orin Nano Super in MAXN_SUPER. Every row below is a separate 10-second window. These are GPU prep + inference times.

| Minimum GPU clock | Median | p95 | p99 |
| --- | ---: | ---: | ---: |
| 306 MHz, original | 11.29 ms | 19.39 ms | 21.46 ms |
| 714 MHz | 5.06 ms | 6.32 ms | 8.32 ms |
| 1020 MHz | 4.13 ms | 5.50 ms | 7.25 ms |
| 306 MHz, restored | 11.37 ms | 19.30 ms | 20.59 ms |

Six more disjoint samples at 1020 MHz gave **4.09 ms median and 5.31 ms p95** across 1,794 frames, with zero reported reader skips in those windows. Host read completion to processed result took 5.09 ms median and 6.45 ms p95. That excludes camera exposure, USB transport, browser rendering and robot communication. Processed FPS stayed around 29.9. The preview displays up to 10 FPS.

The board drew about 6.61 W on average at VDD_IN during the repeat, up from roughly 5.3 W in the original short sample. Peak reported GPU temperature in the repeat was 46.5 °C. This is a short bench measurement. Recheck power, thermals and latency on the robot with stereo and other services active. The 714 MHz option saves power at a cost of about 1 ms in the sweep.

With the faster setting, every grouped result matched the original engine output exactly on 1,061 clip frames plus all 110 stills using 720p CUDA preprocessing. That includes scores, boxes, IDs and recovery flags. Compare clips in the original order because resetting a clip clears active tracks but the ID counter continues. This verifies output consistency. It doesn't fix the robot misses in the detector report.

## What happens on boot

We ran V8 and the motion model together on the Orin Nano Super. In the first five minutes after the services were restarted by a real reboot, **8,979 live Brio frames** ran at 29.93 FPS. From host read completion through processing, p95 was 7.31 ms and the maximum was 13.60 ms. The 14,985 simultaneous two-candidate motion forecasts took 4.76 ms at p95, with a maximum of 11.07 ms. One complete motion update took 17.96 ms and was discarded. [The paired benchmark](https://github.com/Antigro09/FRC-World-Model/blob/main/docs/JETSON_RESULTS.md) includes the follow-up, timing boundaries and misses. Drive commands and stereo observations were generated on localhost. A real team server, robot motion and stereo rig were absent.

The installed private [Kitbot service](../deploy/jetson/v8-kitbot.service.in) uses [the V8 camera profile](../config/v8-kitbot.yaml). The [SD launcher](../deploy/jetson/sd/start) builds and checks an engine on the target board, then starts the same application. On each service start, systemd launches a separate helper, `vision-gpu-<PID>.service`, using the root-owned script at `/opt/vision/scripts/jetson_gpu_floor.py`. It waits until the launcher has become the camera application. Both the running V8 setup and the public FUEL image request 1020 MHz. No shell, desktop or browser session is required after setup.

The GPU minimum applies to the whole device. The helper accepts only a supported clock within the selected power mode. It leaves CPU clocks, GPU maximum, power mode and cooling controls alone. An unsupported setting leaves normal camera startup available. Process exit, SIGTERM, SIGHUP, a lower power ceiling or a GPU or junction temperature at or above 75 °C ends the request. The helper restores the previous minimum if it still owns the value. A forced kill can bypass cleanup. The original minimum here was 306000000 Hz.

On the Jetson after boot, check

```sh
systemctl is-enabled custom-vision
systemctl is-active custom-vision
pid=$(systemctl show custom-vision -p MainPID --value)
systemctl status "vision-gpu-$pid.service"
cat /sys/class/devfreq/17000000.gpu/min_freq
curl -fsS http://127.0.0.1:5801/api/status
# Private Kitbot only
systemctl is-active world-model
curl -fsS http://127.0.0.1:5802/api/status
```

The camera should report a connected TensorRT pipeline and `cuda_preprocess` set to true. To release the clock request for the current process, run `sudo systemctl stop "vision-gpu-$pid.service"`. A camera service restart creates a new request. Closing the preview leaves both services running.

On the private paired profile, [the launcher](../deploy/jetson/paired-start) requests CPUs 0–3 and a scheduler utilization hint of 768 for the camera process on the tested six-core Orin. Motion uses CPUs 4–5 with a hint of 896. Other processes can still use those CPUs. Normal scheduling is retained when a hint is unavailable. The public FUEL-only card has no CPU split.

On a Mac, run the [dashboard shortcut](../deploy/jetson/kitbot-dashboard.command) after verifying the Jetson SSH host key. Enter the Jetson login and address. The shortcut uses local ports 16801 and 16802, checks each response and opens both pages. Return closes the tunnel. Use `--check` to test both services and exit. No password is saved.

The [private motion service](https://github.com/Antigro09/FRC-World-Model/blob/main/docs/JETSON.md) uses a separate CUDA graph. Its local page shows two 160 ms projections when it receives valid accepted drive samples. Both private services look for team 1086. The camera sends observations. The motion process subscribes and displays. The Brio offers no measured stereo or pickup command. The older [preview template](../deploy/jetson/v8-preview.service.in) is available for a camera-only bench with networking disabled. Use just one camera service at a time.

## Repeat the measurements

Use the [bench setup](OCCLUSION.md#repeat-the-jetson-bench-run) first. Collect live measurements before offline profiling so the replay doesn't compete with the camera. Save dashboard CSV exports as `clocktest/s1.csv` through `s4.csv` in the table order. Allow at least 11 seconds after each change. At 1020 MHz collect six disjoint exports at 11-second intervals, named `p1.csv` through `p6.csv`, with `tegrastats --interval 1000` output in `clocktest/preview.log`. The reporter assumes this exact run order.

```sh
"$JETSON_PYTHON" -m scripts.profile_v8_gpu models/engine/bench-settings.json --check-results results >clocktest/parity.jsonl
"$JETSON_PYTHON" -m scripts.profile_v8_gpu models/engine/bench-settings.json --height 800 >clocktest/height800.jsonl
# After copying clocktest back to the laptop
.venv/bin/python -m scripts.jetson_gpu_report data/v8-device/clocktest data/v8-device/gpu-report.json
```

The 800-line test uses a generated BGR image. We haven't tested a physical 1280 × 800 stereo camera here.
