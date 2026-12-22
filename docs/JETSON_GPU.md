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

## Use the faster setting

Run the vision app normally. In a second terminal on the Jetson find its PID, then run the helper from a trusted checkout. Only the helper needs administrator rights. For the current transient preview use the following commands.

```sh
pid=$(systemctl --user show cv8-preview -p MainPID --value)
sudo /usr/bin/python3 -I scripts/jetson_gpu_floor.py "$pid" --mhz 1020
```

The helper holds a **device-wide** minimum frequency while that process lives. It accepts only frequencies reported by the GPU within the current power mode. It leaves CPU clocks, GPU maximum, power mode and cooling controls alone. A process exit, Ctrl+C, SIGTERM, SIGHUP, a lower power limit or a GPU or junction temperature of 75 °C ends the lease. An external change to the minimum takes precedence. Abrupt termination with SIGKILL can bypass cleanup. Check the current minimum with `cat /sys/class/devfreq/17000000.gpu/min_freq`. The original minimum on this board was 306000000 Hz.

For this session, the helper runs in a transient system unit. To stop just the boost use `sudo systemctl stop vision-gpu-preview`. To stop the preview itself use `systemctl --user stop cv8-preview`. Closing Chromium alone leaves the camera service running. Neither unit is installed for boot.

## Repeat the measurements

Use the [bench setup](OCCLUSION.md#repeat-the-jetson-bench-run) first. Collect live measurements before offline profiling so the replay doesn't compete with the camera. Save dashboard CSV exports as `clocktest/s1.csv` through `s4.csv` in the table order. Allow at least 11 seconds after each change. At 1020 MHz collect six disjoint exports at 11-second intervals, named `p1.csv` through `p6.csv`, with `tegrastats --interval 1000` output in `clocktest/preview.log`. The reporter assumes this exact run order.

```sh
"$JETSON_PYTHON" -m scripts.profile_v8_gpu models/engine/bench-settings.json --check-results results >clocktest/parity.jsonl
"$JETSON_PYTHON" -m scripts.profile_v8_gpu models/engine/bench-settings.json --height 800 >clocktest/height800.jsonl
# After copying clocktest back to the laptop
.venv/bin/python -m scripts.jetson_gpu_report data/v8-device/clocktest data/v8-device/gpu-report.json
```

The 800-line test uses a generated BGR image. We haven't tested a physical 1280 × 800 stereo camera here.
