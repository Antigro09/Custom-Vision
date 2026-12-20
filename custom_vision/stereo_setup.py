"""Inspect the Jetson's UVC modes and calibrate synchronized raw stereo pairs."""
import argparse
import json
import math
from pathlib import Path
import shutil
import subprocess
import time

import cv2
import numpy as np

from .calibration import validate_calibration
from .stereo import split_pair, validate_transport


def inspect():
    """Enumerate advertised formats without streaming or changing any controls."""
    command = shutil.which("v4l2-ctl")
    if not command:
        raise RuntimeError("Run inspect on the Jetson with v4l-utils installed")
    subprocess.run([command, "--list-devices"], check=True, timeout=10)
    for path in sorted(Path("/dev").glob("video[0-9]*")):
        print(f"\n{path}", flush=True)
        subprocess.run([command, "-d", str(path), "--list-formats-ext"], check=False, timeout=10)


def capture(args):
    from .app import open_camera
    stereo = {"format": "sbs_left_first"}
    if args.right is not None:
        stereo.update(format="dual_v4l2", right_source=args.right, max_skew_ms=args.skew_ms)
    camera = dict(source=args.left, width=args.width, height=args.height, backend="v4l2",
                  fps=args.fps, fourcc="MJPG", stereo=stereo)
    if (not args.left.startswith("/dev/") or not 1 <= args.fps <= 240 or args.width < 32
            or args.height < 32 or not 1 <= args.count <= 200 or not .05 <= args.interval <= 30):
        raise ValueError("use a /dev/ camera, valid MJPG mode and a bounded capture series")
    validate_transport(camera)
    args.output.mkdir(parents=True, exist_ok=False)
    handle = open_camera(camera)
    frames = []
    try:
        for index in range(args.count):
            time.sleep(args.interval)
            ok, image = handle.read()
            if not ok:
                raise RuntimeError("failed to acquire a synchronized pair")
            pair = split_pair(image, handle.last_capture_monotonic, camera)
            for eye in ("left", "right"):
                path = args.output / f"{eye}-{index:03d}.png"
                if not cv2.imwrite(str(path), getattr(pair, eye)):
                    raise OSError(f"could not save {path}")
            frames.append(dict(index=index, host_read_s=pair.captured_s,
                               device_skew_ms=getattr(handle, "last_skew_ms", None)))
            print(f"Captured pair {index + 1}/{args.count} at {pair.left.shape[1]}x{pair.left.shape[0]} per eye",
                  flush=True)
    finally:
        if handle.release() is False:
            raise RuntimeError("capture thread did not release the camera")
    (args.output / "pairs.json").write_text(json.dumps(dict(request=camera, frames=frames), indent=2)+"\n")


def grid(cols, rows, square_m):
    if not (3 <= cols <= 40 and 3 <= rows <= 40 and .001 <= square_m <= .25):
        raise ValueError("use inner corner counts and measured square side in meters")
    obj = np.zeros((rows*cols, 3), np.float32)
    obj[:, :2] = np.mgrid[:cols, :rows].T.reshape(-1, 2) * square_m
    return obj


def observations(directory, cols, rows):
    """Reject missing or repeated pairs and mismatched image sizes."""
    left_files = sorted(directory.glob("left-*.png"))
    if {p.name[5:] for p in left_files} != {p.name[6:] for p in directory.glob("right-*.png")}:
        raise ValueError("incomplete stereo pairs")
    size = None
    pairs = []
    for path in left_files:
        corners = []
        for image_path in (path, directory/("right-"+path.name[5:])):
            image = cv2.imread(str(image_path), cv2.IMREAD_GRAYSCALE)
            if image is None:
                raise ValueError("unreadable stereo input")
            size = size or image.shape[::-1]
            if size != image.shape[::-1]:
                raise ValueError("mixed image sizes")
            ok, points = cv2.findChessboardCornersSB(image, (cols, rows), flags=cv2.CALIB_CB_NORMALIZE_IMAGE)
            if not ok:
                break
            corners.append(points)
        if len(corners) != 2:
            continue
        # A symmetric board can be enumerated in the opposite direction in one eye.
        if np.dot(*(p[-1, 0]-p[0, 0] for p in corners)) < 0:
            corners[1] = corners[1][::-1].copy()
        if not any(np.mean(np.linalg.norm(corners[0]-a, axis=2)) < 3. for a, _ in pairs):
            pairs.append(tuple(corners))
    return size, pairs, len(left_files)-len(pairs)


def fit(size, pairs, cols, rows, square_m):
    """Hold every fifth pair out of fitting and check vertical error and depth scale."""
    obj = grid(cols, rows, square_m)
    if len(pairs) < 15:
        raise ValueError("need at least 15 different stereo chessboard views")
    if any(p.shape != (rows*cols, 1, 2) or not np.isfinite(p).all() for pair in pairs for p in pair):
        raise ValueError("invalid stereo corner set")
    held = pairs[::5]
    train = [pair for i, pair in enumerate(pairs) if i % 5]
    objects = [obj] * len(train)
    left, right = map(list, zip(*train))
    spread = np.ptp([p.mean(axis=(0, 1)) for p in left], axis=0)
    if np.any(spread < .15*np.asarray(size)):
        raise ValueError("move the board across the frame, tilt and vary its distance")
    _, kl, dl, _, _ = cv2.calibrateCamera(objects, left, size, None, None)
    _, kr, dr, _, _ = cv2.calibrateCamera(objects, right, size, None, None)
    rms, kl, dl, kr, dr, rotation, translation, _, _ = cv2.stereoCalibrate(
        objects, left, right, kl, dl, kr, dr, size, flags=cv2.CALIB_FIX_INTRINSIC)
    if not 0 <= rms <= 1.:
        raise ValueError(f"excessive stereo reprojection RMS {rms:.3f} px")
    rl, rr, pl, pr, *_ = cv2.stereoRectify(kl, dl, kr, dr, size, rotation, translation,
                                         flags=cv2.CALIB_ZERO_DISPARITY, alpha=0)
    baseline = float(-pr[0, 3]/pr[0, 0])
    if not .005 <= baseline <= 1. or abs(pr[1, 3]) > 1e-6:
        raise ValueError("expected horizontal, left-first stereo. Verify eye order and square size")
    errors, scales = [], []
    for a, b in held:
        l = cv2.undistortPoints(a, kl, dl, R=rl, P=pl).reshape(-1, 2)
        r = cv2.undistortPoints(b, kr, dr, R=rr, P=pr).reshape(-1, 2)
        errors.extend(np.abs(l[:, 1]-r[:, 1]))
        disparity = l[:, 0]-r[:, 0]
        if np.min(disparity) <= 0:
            raise ValueError("nonpositive disparity on held-out checkerboard")
        points = cv2.triangulatePoints(pl, pr, l.T, r.T)
        xyz = (points[:3]/points[3]).T.reshape(rows, cols, 3)
        if not np.isfinite(xyz).all() or xyz[:, :, 2].min() <= 0:
            raise ValueError("invalid held-out depth")
        for line in (xyz, xyz.swapaxes(0, 1)):
            span = np.linalg.norm(line[:, -1] - line[:, 0], axis=-1)
            scales.extend(abs(span / ((line.shape[1]-1)*square_m) - 1))
    vertical = float(np.percentile(errors, 95))
    scale = float(np.percentile(scales, 95))
    if not vertical <= 1. or not scale <= .05:
        raise ValueError(f"held-out errors too large, vertical p95 {vertical:.3f} px, span p95 {scale:.1%}")

    def lens(k, d, r):
        return dict(camera_matrix=k.tolist(), dist_coeffs=d.ravel().tolist(), rotation=r.tolist())

    return validate_calibration(dict(
        width=size[0], height=size[1], camera_matrix=pl[:, :3].tolist(), dist_coeffs=[0.]*5,
        stereo_baseline_m=baseline,
        stereo_rectification=dict(left=lens(kl, dl, rl), right=lens(kr, dr, rr)),
        stereo_validation=dict(training_pairs=len(train), held_pairs=len(held), square_m=square_m,
                               reprojection_rms_px=rms, vertical_p95_px=vertical, span_p95_fraction=scale)))


def calibrate(args):
    grid(args.cols, args.rows, args.square_m)
    size, pairs, rejected = observations(args.input, args.cols, args.rows)
    result = fit(size, pairs, args.cols, args.rows, args.square_m)
    result["stereo_validation"]["rejected_pairs"] = rejected
    args.output.parent.mkdir(exist_ok=True, parents=True)
    with args.output.open("x") as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write("\n")
    print(json.dumps({k: result[k] for k in ("stereo_baseline_m", "stereo_validation")}, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(required=True)
    commands.add_parser("inspect").set_defaults(run=lambda _: inspect())
    record = commands.add_parser("capture")
    record.set_defaults(run=capture)
    record.add_argument("--left", required=True, help="packed UVC device or left device")
    record.add_argument("--right", help="only for two devices on a common hardware clock")
    record.add_argument("--skew-ms", type=float, default=2.)
    record.add_argument("--width", type=int, required=True, help="packed width or each device width")
    record.add_argument("--height", type=int, required=True)
    record.add_argument("--fps", type=int, required=True)
    record.add_argument("--count", type=int, default=32)
    record.add_argument("--interval", type=float, default=2.)
    record.add_argument("--output", type=Path, required=True)
    solve = commands.add_parser("calibrate")
    solve.set_defaults(run=calibrate)
    solve.add_argument("--input", type=Path, required=True)
    solve.add_argument("--cols", type=int, required=True)
    solve.add_argument("--rows", type=int, required=True)
    solve.add_argument("--square-m", type=float, required=True)
    solve.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.run(args)


if __name__ == "__main__":
    main()
