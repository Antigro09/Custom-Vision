"""Discover real UVC capabilities and apply only controls a device advertises.

No fixed camera capability claims and no shell execution. MJPEG capture mode
validation is based on discrete tuples reported by v4l2-ctl, not guessed rates.
"""
from pathlib import Path
import re
import shutil
import subprocess


_SUPPORTED_TYPES = {"int", "bool", "menu", "intmenu"}
_DEVICE = re.compile(r"/dev/video[0-9]+$")


def device_path(source):
    if isinstance(source, bool):
        raise ValueError("Camera source must be a UVC device")
    if isinstance(source, int) and source >= 0:
        source = f"/dev/video{source}"
    if not isinstance(source, str):
        raise ValueError("Camera source must be a UVC device")
    path = str(Path(source).resolve())
    if not _DEVICE.fullmatch(path):
        raise ValueError("Controls require /dev/videoN or a stable symlink to it")
    return path


def _run(source, *arguments):
    binary = shutil.which("v4l2-ctl")
    if not binary:
        raise RuntimeError("v4l2-ctl is unavailable; install the v4l-utils system package")
    result = subprocess.run([binary, "--device", device_path(source), *arguments],
                            capture_output=True, text=True, timeout=4, check=False)
    if result.returncode:
        raise RuntimeError(result.stderr.strip() or result.stdout.strip() or "UVC operation failed")
    return result.stdout


def parse_modes(output):
    """Return only explicit format/resolution/frame-rate tuples from the driver."""
    fourcc = None
    size = None
    modes = []
    for line in output.splitlines():
        fmt = re.search(r"\[\d+\]: '(.{4})'", line)
        if fmt:
            fourcc, size = fmt.group(1), None
        resolution = re.search(r"Size: Discrete (\d+)x(\d+)", line)
        if resolution:
            size = tuple(map(int, resolution.groups()))
        elif "Size:" in line:
            size = None
        rate = re.search(r"Interval: Discrete .*\(([0-9.]+) fps\)", line)
        if rate and size and fourcc:
            mode = {"fourcc": fourcc, "width": size[0], "height": size[1], "fps": float(rate.group(1))}
            if mode not in modes:
                modes.append(mode)
    return modes


def parse_controls(output):
    controls = []
    current = None
    for line in output.splitlines():
        match = re.match(r"\s*([a-zA-Z0-9_]+)\s+0x[0-9a-fA-F]+\s+\((\w+)\)\s*:\s*(.*)", line)
        if match:
            name, kind, attributes = match.groups()
            current = {"name": name, "type": kind, "menu": {}}
            for key in ("min", "max", "step", "default", "value"):
                value = re.search(rf"\b{key}=(-?\d+)", attributes)
                if value:
                    current[key] = int(value.group(1))
            if kind == "bool":
                current.setdefault("min", 0)
                current.setdefault("max", 1)
            current.setdefault("step", 1)
            flags = attributes.split("flags=", 1)[-1] if "flags=" in attributes else ""
            current["flags"] = [part.strip() for part in flags.split(",") if part.strip()]
            current["writable"] = kind in _SUPPORTED_TYPES and not any(
                flag in {"read-only", "disabled", "inactive"} for flag in current["flags"])
            controls.append(current)
        elif current and current["type"] in {"menu", "intmenu"}:
            entry = re.match(r"\s+(-?\d+):\s+(.+)", line)
            if entry:
                current["menu"][entry.group(1)] = entry.group(2).strip()
    return controls


def describe_device(source):
    path = device_path(source)
    name_file = Path("/sys/class/video4linux") / Path(path).name / "name"
    name = name_file.read_text().strip() if name_file.exists() else Path(path).name
    return {"source": path, "name": name,
            "modes": parse_modes(_run(path, "--list-formats-ext")),
            "controls": parse_controls(_run(path, "--list-ctrls-menus"))}


def _aliases(directory):
    aliases = {}
    for link in sorted(directory.glob("*")):
        try:
            target = str(link.resolve(strict=True))
        except (OSError, RuntimeError):
            continue  # The camera may have been unplugged during discovery.
        if _DEVICE.fullmatch(target) and link.is_symlink():
            aliases.setdefault(target, []).append(str(link))
    return aliases


def discover_devices():
    devices = []
    aliases = _aliases(Path("/dev/v4l/by-id"))
    for path in sorted(Path("/dev").glob("video[0-9]*")):
        try:
            device = describe_device(str(path))
            if str(path) in aliases:
                device["aliases"] = aliases[str(path)]
            devices.append(device)
        except (ValueError, OSError, RuntimeError, subprocess.TimeoutExpired) as exc:
            devices.append({"source": str(path), "name": path.name, "modes": [], "controls": [], "error": str(exc)})
    return {"available": shutil.which("v4l2-ctl") is not None, "devices": devices,
            "note": "Only driver-advertised discrete modes and UVC controls are offered."}


def validate_controls(controls, descriptors):
    if not isinstance(controls, dict):
        raise ValueError("Camera controls must be a mapping of UVC control names to integers")
    advertised = {item["name"]: item for item in descriptors}
    for name, value in controls.items():
        spec = advertised.get(name)
        if not spec or not spec.get("writable"):
            raise ValueError(f"Control {name} is unsupported, inactive, or read-only")
        if isinstance(value, bool) or not isinstance(value, int):
            raise ValueError(f"Control {name} must be an integer")
        if "min" not in spec or "max" not in spec:
            raise ValueError(f"Control {name} has no safe advertised range")
        if not spec["min"] <= value <= spec["max"]:
            raise ValueError(f"Control {name} must be in [{spec['min']}, {spec['max']}]")
        if (value - spec["min"]) % max(1, spec.get("step", 1)):
            raise ValueError(f"Control {name} must follow the advertised step")
        if spec.get("menu") and str(value) not in spec["menu"]:
            raise ValueError(f"Control {name} must use an advertised menu option")
    return dict(controls)


def apply_controls(source, controls):
    """Validate the whole batch before even the first mode switch."""
    if not controls:
        return {}
    path = device_path(source)
    descriptors = parse_controls(_run(path, "--list-ctrls-menus"))
    # A saved manual setting must also work after booting in auto mode.
    # Validate the timer range before switching, then check writability again.
    for mode, timer in (("auto_exposure", "exposure_time_absolute"),
                        ("exposure_auto", "exposure_absolute")):
        if controls.get(mode) != 1 or timer not in controls:
            continue
        by_name = {item["name"]: item for item in descriptors}
        if by_name.get(timer, {}).get("flags") == ["inactive"]:
            staged = [dict(d, writable=True) if d["name"] == timer else d for d in descriptors]
            validate_controls(controls, staged)
            prior = by_name[mode]["value"]
            _run(path, "--set-ctrl", f"{mode}=1")
            try:
                rest = {k: v for k, v in controls.items() if k != mode}
                actual = apply_controls(path, rest)
                return {mode: 1, **actual}
            except Exception:
                _run(path, "--set-ctrl", f"{mode}={prior}")
                raise
    values = validate_controls(controls, descriptors)
    # Drivers commonly need auto flags first. All names came from enumeration.
    names = sorted(values, key=lambda name: ("auto" not in name, name))
    _run(path, "--set-ctrl", ",".join(f"{name}={values[name]}" for name in names))
    actual = {item["name"]: item.get("value") for item in parse_controls(_run(path, "--list-ctrls-menus"))}
    return {name: actual.get(name) for name in names}


def restore_controls(source, controls):
    """Reapply a saved readback without walking a quantized shutter up at each start."""
    actual = apply_controls(source, controls)
    for mode, timer in (("auto_exposure", "exposure_time_absolute"),
                        ("exposure_auto", "exposure_absolute")):
        if controls.get(mode) != 1 or actual.get(mode) != 1 or timer not in controls:
            continue
        requested, observed = controls[timer], actual.get(timer)
        if type(observed) is not int or observed <= requested:
            continue
        # Some UVC drivers report the top of a shutter interval and round
        # that value up yet again on write. Try once inside the lower bin.
        # Only shorten an overlong exposure. Validate again against the device.
        candidate = requested - (observed - requested)
        if candidate < 1:
            continue
        try:
            corrected = apply_controls(source, {timer: candidate})[timer]
        except ValueError:
            continue  # Lower value outside the advertised range or step.
        if type(corrected) is int and abs(corrected - requested) < observed - requested:
            actual[timer] = corrected
        else:
            actual[timer] = apply_controls(source, {timer: requested})[timer]
    return actual


def latch_manual_gain(source, target):
    """Latch an explicit manual gain after startup, even on a stale UVC readback.

    On some cameras STREAMON replaces the hardware's gain without changing
    the driver's cached value. A write of that same value can be ignored.
    Select one adjacent advertised step, then restore the saved gain before
    publishing. Never probe outside the advertised range.
    """
    path = device_path(source)
    descriptors = parse_controls(_run(path, "--list-ctrls-menus"))
    validate_controls({"gain": target}, descriptors)
    spec = next(d for d in descriptors if d["name"] == "gain")
    if spec["type"] != "int":
        raise ValueError("Expected an integer gain control")
    step = max(1, spec.get("step", 1))
    adjacent = target-step if target-step >= spec["min"] else target+step
    try:
        if adjacent <= spec["max"]:
            _run(path, "--set-ctrl", f"gain={adjacent}")
    finally:
        _run(path, "--set-ctrl", f"gain={target}")


def verify_stream_exposure(camera):
    """Check a manual timer after STREAMON, when some drivers quantize it again."""
    controls = camera["controls"]
    for mode, timer in (("auto_exposure", "exposure_time_absolute"),
                        ("exposure_auto", "exposure_absolute")):
        if controls.get(mode) != 1 or timer not in controls:
            continue
        # The first read can still be the driver's cached pre-stream value.
        # Bound retries to startup. No control I/O belongs in steady-state inference.
        changed = False
        for _ in range(2):
            state = exposure_state(camera["source"], camera["fps"])
            if not state:
                break
            if state["auto"] or state["ticks"] != controls[timer]:
                restore_controls(camera["source"], {mode: 1, timer: controls[timer]})
                changed = True
        if "gain" in controls:
            latch_manual_gain(camera["source"], controls["gain"])
            changed = True
        return changed
    return False


def exposure_state(source, fps):
    """Describe standard V4L2 exposure controls in units of 100 microseconds."""
    controls = {item["name"]: item for item in parse_controls(_run(source, "--list-ctrls-menus"))}
    mode = controls.get("auto_exposure") or controls.get("exposure_auto")
    timer = controls.get("exposure_time_absolute") or controls.get("exposure_absolute")
    if not mode or not timer or not mode["writable"] or "1" not in mode["menu"]:
        return None
    # V4L2 enumerates 0 = auto, 1 = manual, 2 = shutter priority, 3 = aperture priority.
    automatic = next((m for m in (mode.get("value"), 3, 0)
                      if m in (3, 0) and str(m) in mode["menu"]), None)
    if (automatic is None or mode.get("value") not in (0, 1, 3)
            or timer["type"] != "int" or not {"value", "min", "max"} <= timer.keys()
            or (not timer["writable"] and timer["flags"] != ["inactive"])):
        return None
    lo, step = max(1, timer["min"]), max(1, timer["step"])
    # Never request a manual integration longer than one configured frame.
    hi = min(timer["max"], int(10000 / fps))
    lo += (timer["min"] - lo) % step
    hi -= (hi - lo) % step
    if hi < lo:
        return None
    return {"mode_key": mode["name"], "time_key": timer["name"], "auto_mode": automatic,
            "auto": mode["value"] != 1, "ticks": timer["value"], "min": lo, "max": hi, "step": step}


def exposure_values(state, auto, ticks=None):
    if type(auto) is not bool or (auto and ticks is not None):
        raise ValueError("Select automatic exposure or supply a manual exposure")
    if auto:
        return {state["mode_key"]: state["auto_mode"]}
    if (type(ticks) is not int or not state["min"] <= ticks <= state["max"]
            or (ticks - state["min"]) % state["step"]):
        raise ValueError("Exposure is outside the camera range or the frame period")
    return {state["mode_key"]: 1, state["time_key"]: ticks}
