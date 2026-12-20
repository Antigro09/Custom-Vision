"""Fit one pinhole camera from a 10 by 7 checkerboard on a flat display.

The unit of square size cancels from the intrinsic fit. No measured target
distance, field coordinates, or robot extrinsics are produced or activated.
Run from the project root with python -m scripts.screen_calibration.
"""
import argparse
import json
from pathlib import Path
import time

import cv2 as cv
import numpy as np

from custom_vision.calibration import validate_calibration
from custom_vision.calibration_session import write_json

PATTERN = (9, 6)
MINIMUM = 25


def distance(a, b):
    """Handle either corner order from OpenCV."""
    return min(np.linalg.norm(x-b, axis=1).mean() for x in (a, a[::-1]))


def fit(views, size):
    points = np.asarray([v["points"] for v in views], np.float32)
    if len(views) < MINIMUM or points.shape != (len(views), 54, 2) or not np.isfinite(points).all():
        raise ValueError("Need at least 25 complete checkerboard views")
    width, height = size
    if (points < 0).any() or (points >= [width, height]).any():
        raise ValueError("Checkerboard corners outside the capture resolution")
    hull = cv.convexHull(points.reshape(-1, 2))
    coverage = cv.contourArea(hull) / (width * height)
    spread = np.ptp(points.mean(axis=1), axis=0)
    perimeter = points[:, [0, 8, 53, 45]]
    edges = np.linalg.norm(perimeter - np.roll(perimeter, 1, axis=1), axis=2)
    if (edges < 1).any() or coverage < .35 or np.any(spread < .2 * np.asarray(size)):
        raise ValueError("Move the board toward all four corners and vary distance")
    if np.max(np.abs(np.log(edges[:, :2] / edges[:, 2:]))) < .10:
        raise ValueError("Need more board tilt to constrain the lens fit")
    board = np.zeros((54, 3), np.float32)
    board[:, :2] = np.mgrid[:9, :6].T.reshape(-1, 2)
    images = points.reshape(-1, 54, 1, 2)

    def solve(ids):
        return cv.calibrateCameraExtended([board] * len(ids), [images[i] for i in ids],
                                          size, None, None, flags=cv.CALIB_FIX_K3)[:3]

    errors = []
    for fold in range(5):
        _, lens, dist = solve([i for i in range(len(views)) if i % 5 != fold])
        for obs in images[fold::5]:
            ok, rot, translation = cv.solvePnP(board, obs, lens, dist, flags=cv.SOLVEPNP_ITERATIVE)
            if not ok or translation[2, 0] <= 0:
                raise ValueError("Unstable held-out board pose")
            predicted = cv.projectPoints(board, rot, translation, lens, dist)[0]
            errors.append(float(np.sqrt(np.mean(np.sum(np.square(obs-predicted), axis=2)))))
    rms, lens, dist = solve(range(len(views)))
    report = dict(width=width, height=height, distortion_model="opencv_pinhole",
                  camera_matrix=lens.tolist(), dist_coeffs=dist.ravel().tolist(), rms_px=rms,
                  source="9x6 corners on a flat display, fixed k3", views=len(views),
                  cv_rms_px=float(np.sqrt(np.mean(np.square(errors)))),
                  cv_p95_view_rms_px=float(np.percentile(errors, 95)),
                  coverage_fraction=coverage,
                  cv_method="Five rotating view folds. Pose refitted for each unseen board. Intrinsic check only.")
    validate_calibration(report)
    if not (rms < .60 and report["cv_p95_view_rms_px"] < .90 and np.isfinite(errors).all()
            and 0 < lens[0, 2] < width and 0 < lens[1, 2] < height):
        raise ValueError("Poor fit. Check focus, flatness, camera mode, and pose diversity")
    return report


def capture(camera, count, seconds, corners_path):
    from custom_vision.app import open_camera
    if "stereo" in camera:
        raise ValueError("Use stereo_setup for a stereo pair")
    width, height = camera["width"], camera["height"]
    views = []
    source = open_camera(camera)
    try:
        deadline = time.monotonic() + seconds
        last = None
        saved = 0.
        while len(views) < count and time.monotonic() < deadline:
            ok, frame = source.read()
            if not ok or frame is None:
                raise RuntimeError("Camera unavailable")
            if frame.shape[:2] != (height, width):
                raise ValueError("Camera mode changed")
            gray = frame if frame.ndim == 2 else cv.cvtColor(frame, cv.COLOR_BGR2GRAY)
            ok, corners = cv.findChessboardCornersSB(gray, PATTERN, flags=cv.CALIB_CB_NORMALIZE_IMAGE)
            message = "Keep all 10 × 7 squares visible."
            if ok:
                points = corners.reshape(-1, 2)
                now = time.monotonic()
                if last is None or distance(points, last) > 16 or now - saved < .38:
                    message = "Hold still for a moment."
                elif any(distance(points, np.asarray(v["points"])) < 19 for v in views):
                    message = "Try a different angle, position or distance."
                else:
                    sharp = float(cv.estimateChessboardSharpness(gray, PATTERN, corners)[0][0])
                    if 0 < sharp < 5.8:
                        views.append(dict(points=points.tolist(), sharp=sharp))
                        if corners_path:
                            write_json(corners_path, dict(width=width, height=height, views=views))
                        saved = now
                        message = "Saved. Tilt the camera or move toward another corner."
                    else:
                        message = "Image is blurry. Hold still or move farther away."
                last = points
            else:
                last = None
            print(f"{len(views)} / {count}  •  {message}", flush=True)
    finally:
        source.release()
    return views, (width, height)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    source = cli.add_mutually_exclusive_group(required=True)
    source.add_argument("--config", type=Path, help="Local configuration, with the dashboard stopped")
    source.add_argument("--input", type=Path, help="Re-fit a saved corner file without opening a camera")
    cli.add_argument("--corners", type=Path, help="Save corner coordinates only. No images are stored")
    cli.add_argument("--output", required=True, type=Path, help="New calibration file. Never replaces an active file")
    cli.add_argument("--views", type=int, default=36)
    cli.add_argument("--seconds", type=int, default=150)
    cli.add_argument("--pipeline", default="front_tags")
    args = cli.parse_args()
    if args.views < MINIMUM or args.seconds < 1 or (args.corners and args.input):
        cli.error("Use 25 or more views and positive seconds. --corners requires --config.")
    for dest in (args.output, args.corners):
        if dest:
            if dest.exists() or (args.corners and args.output.resolve() == args.corners.resolve()):
                cli.error("Choose distinct new output and corner paths")
            dest.parent.mkdir(parents=True, exist_ok=True)
    if args.input:
        record = json.loads(args.input.read_text())
        views, size = record["views"], (record["width"], record["height"])
    else:
        from custom_vision.config import load_config
        config = load_config(args.config)
        cameras = [p["camera"] for p in config["pipelines"] if p["name"] == args.pipeline]
        if len(cameras) != 1:
            cli.error("Select one configured pipeline")
        views, size = capture(cameras[0], args.views, args.seconds, args.corners)
    report = fit(views, size)
    with args.output.open("x") as f:
        json.dump(report, f, indent=2, allow_nan=False)
        f.write("\n")
    print(f'Saved {len(views)} views. RMS {report["rms_px"]:.3f} px, held-out RMS {report["cv_rms_px"]:.3f} px.')


if __name__ == "__main__":
    main()
