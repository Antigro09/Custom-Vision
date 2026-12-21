"""Separate portrait practice clip. Interpolate visible extents between hand-reviewed keyframes."""

from pathlib import Path

import cv2
import numpy as np

from scripts.close_data import ROOT
from scripts.joint_data import digest

FILM = Path("data/v8-lab/jranderson6364--frc-2026-portfolio3.mp4")
SHA = "29bce29cb72787d55356eb10c54a03e9e44cccfe3de4218c3d77b64dbc7f5f6b"
# Every fifth frame from 20 through 130. Values in the 208x168 annotation viewport.
KEYS = [
    (8, 8, 198, 141),
    (0, 14, 193, 152),
    (0, 12, 202, 166),
    (0, 10, 204, 168),
    (10, 8, 201, 157),
    (0, 8, 181, 147),
    (0, 7, 200, 163),
    (0, 6, 208, 163),
    (0, 11, 203, 142),
    (0, 6, 205, 165),
    (14, 4, 208, 158),
    (0, 4, 186, 154),
    (0, 15, 208, 163),
    (0, 6, 206, 140),
    (0, 16, 208, 158),
    (17, 4, 197, 141),
    (0, 9, 204, 157),
    (0, 9, 208, 146),
    (0, 7, 195, 156),
    (8, 2, 208, 153),
    (0, 4, 181, 149),
    (0, 8, 203, 156),
    (0, 12, 195, 141),
]


def turn(path=FILM):
    if digest(path) != SHA:
        raise ValueError("Changed practice film")
    folder = ROOT / "occlusion-v8" / "turn"
    folder.mkdir(exist_ok=True, parents=True)
    cap = cv2.VideoCapture(str(path))
    fps = cap.get(cv2.CAP_PROP_FPS)
    try:
        for i in range(131):
            ok, im = cap.read()
            if not ok or im.shape != (568, 320, 3) or not 29 < fps <= 30:
                raise ValueError("Wrong practice clip mode")
            if i < 16:
                continue
            p = folder / f"{i}.png"
            if not cv2.imwrite(str(p), im):
                raise OSError(p)
            entry = {"index": i, "sha256": digest(p)}
            if i >= 20:
                box = np.array(
                    [np.interp(i, range(20, 131, 5), col) for col in zip(*KEYS)]
                ) * np.array([320 / 208, 318 / 168] * 2) + [0, 153, 0, 153]
                entry.update(role="new", boxes=[box.round().astype(int).tolist()])
            yield p, entry, i / fps
    finally:
        cap.release()
