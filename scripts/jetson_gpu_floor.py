"""Hold a supported Orin GPU frequency floor while a specific vision process lives.

Run as a separate privileged helper with the system Python in isolated mode.
Never start the vision application or browser as root.
"""

import argparse
import fcntl
import os
from pathlib import Path
import select
import signal


GPU = Path("/sys/class/devfreq/17000000.gpu")
THERMAL = Path("/sys/class/thermal")
LIMIT_MC = 75_000  # Conservative bench cutoff, independent of firmware protections.


def guard(frequency, wait, gpu=GPU, thermal=THERMAL):
    floor, ceiling = gpu / "min_freq", gpu / "max_freq"
    sensors = [
        z / "temp" for z in thermal.glob("thermal_zone*")
        if (z / "type").read_text().strip() in ("gpu-thermal", "tj-thermal")
    ]
    if not sensors:
        raise RuntimeError("No GPU or junction temperature available")

    def cool():
        return all(0 < int(sensor.read_text()) < LIMIT_MC for sensor in sensors)

    # Serialize cooperating users. A second instance must not restore a stale floor.
    with floor.open("r") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        old = int(floor.read_text())
        supported = {int(n) for n in (gpu / "available_frequencies").read_text().split()}
        if frequency not in supported or frequency > int(ceiling.read_text()):
            raise ValueError("Frequency unsupported by the active power mode")
        if frequency <= old or not cool() or wait(0):
            return
        try:
            floor.write_text(f"{frequency}\n")
            if int(floor.read_text()) != frequency:
                raise RuntimeError("GPU did not accept requested minimum")
            print(f"GPU minimum {old} -> {frequency} Hz", flush=True)
            while not wait(1000):
                if int(floor.read_text()) != frequency:
                    break  # Respect another controller changing the setting.
                if not cool() or int(ceiling.read_text()) < frequency:
                    break
        finally:
            if int(floor.read_text()) == frequency:
                # Do not exceed a newly lowered power-mode limit.
                restore = min(old, int(ceiling.read_text()))
                floor.write_text(f"{restore}\n")
                print(f"Restored GPU minimum to {restore} Hz", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("pid", type=int, help="PID of python -m custom_vision.app")
    parser.add_argument("--mhz", type=int, default=714)
    parser.add_argument("--wait-exec", action="store_true",
                        help="Wait for the SD launcher to finish first-boot engine compilation")
    args = parser.parse_args()
    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, stop)
    fd = os.pidfd_open(args.pid)
    try:
        poll = select.poll()
        poll.register(fd, select.POLLIN)
        # The SD launcher execs Python in place after provisioning the engine.
        # The pidfd prevents following a recycled PID when startup fails.
        for _ in range(1800 if args.wait_exec else 1):
            if stopping or poll.poll(0):
                return
            argv = (Path("/proc") / str(args.pid) / "cmdline").read_bytes().split(b"\0")
            if argv[1:3] == [b"-m", b"custom_vision.app"]:
                break
            if not args.wait_exec or argv[1:2] != [b"/opt/vision/bin/start"]:
                raise ValueError("Expected Custom Vision or its SD launcher")
            if poll.poll(1000):
                return
        else:
            raise TimeoutError("Vision did not start within 30 minutes")
        guard(args.mhz * 1_000_000, lambda ms: stopping or poll.poll(ms))
    finally:
        os.close(fd)


if __name__ == "__main__":
    main()
