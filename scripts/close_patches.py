"""Training-only cutouts from the reviewed practice clips. Every output is synthetic."""

import cv2
import numpy as np

from scripts.close_data import CACHE, ROOT, examples
from scripts.robot_features import cache, extractor
from scripts.train_mounted import BASE

# Source polygons are in the 320 x 180 annotation coordinate system.
OUTLINES = {
    "c108": [(0, 121), (50, 107), (138, 94), (139, 109), (120, 141), (0, 159)],
    "c126": [(0, 106), (120, 98), (121, 114), (103, 147), (0, 162)],
    "c289": [
        (117, 35),
        (145, 26),
        (181, 24),
        (198, 34),
        (198, 47),
        (131, 54),
        (117, 45),
    ],
    "c297": [
        (147, 22),
        (174, 24),
        (205, 24),
        (235, 40),
        (232, 54),
        (157, 46),
        (147, 33),
    ],
    "c300": [(98, 28), (142, 24), (173, 29), (191, 43), (189, 60), (111, 56)],
    "c459": [
        (32, 116),
        (78, 99),
        (109, 83),
        (176, 81),
        (220, 108),
        (243, 112),
        (260, 148),
        (249, 164),
        (46, 151),
    ],
    "c463": [
        (7, 98),
        (15, 55),
        (31, 47),
        (31, 8),
        (160, 0),
        (168, 24),
        (204, 30),
        (220, 76),
        (9, 127),
    ],
    "k1390": [
        (126, 148),
        (142, 98),
        (171, 111),
        (212, 108),
        (276, 128),
        (276, 146),
        (184, 172),
        (144, 166),
    ],
}


def patch(im, name):
    h, w = im.shape[:2]
    poly = np.round(np.asarray(OUTLINES[name]) * [w / 320, h / 180]).astype(np.int32)
    mask = cv2.fillPoly(np.zeros((h, w), np.uint8), [poly], 255)
    x, y, w, h = cv2.boundingRect(mask)
    return np.dstack([im, mask])[y : y + h, x : x + w]


def compose(image, patches, rng, index):
    w, h = [(640, 400), (420, 700), (480, 640), (640, 360), (512, 512)][index % 5]
    frame = cv2.resize(image, (w, h), interpolation=cv2.INTER_AREA)
    if rng.random() < 0.5:
        frame = cv2.flip(frame, 1)
    src = patches[rng.integers(len(patches))]
    pw = int(w * rng.uniform(0.18, 0.86))
    ph = int(min(h * 0.65, pw * rng.uniform(0.21, 0.51)))
    x = int(rng.uniform(-0.18 * pw, w - 0.82 * pw))
    y = int(rng.uniform(0.08 * h, h - ph))
    if rng.random() < 0.5:
        src = cv2.flip(src, 1)
    if rng.random() < 0.27:
        src = src[:, :, [2, 1, 0, 3]]
    rgba = cv2.resize(src, (pw, ph), interpolation=cv2.INTER_AREA).astype(np.float32)
    a, b = max(0, x), min(x + pw, w)
    overlay = rgba[:, a - x : b - x]
    m = cv2.GaussianBlur(overlay[:, :, 3] / 255, (3, 3), 0.8)[:, :, None]
    fg = overlay[:, :, :3] * rng.uniform(0.68, 1.24) + rng.uniform(-12, 14)
    roi = frame[y : y + ph, a:b]
    roi[:] = np.clip(m * fg + (1 - m) * roi, 0, 255).astype(np.uint8)
    if rng.random() < 0.45:
        frame = cv2.blur(frame, (int(rng.choice([3, 5, 7])), 1))
    if rng.random() < 0.25:
        frame = cv2.cvtColor(
            cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), cv2.COLOR_GRAY2BGR
        )
    return frame, [[a, y, b, y + ph]]


def generate():
    training = [
        r
        for subset in ("labels", "drive")
        for r in examples(ROOT / "close-v6" / subset)
    ]
    patches = [
        patch(cv2.imread(str(p)), p.stem) for p, _, _ in training if p.stem in OUTLINES
    ]
    if len(patches) != len(OUTLINES):
        raise ValueError("Missing cutout source")
    backgrounds = [r for r in training if not r[1]]

    def augment(frame, truth, seed):
        if truth:
            raise ValueError("Only reviewed empty scenes can serve as backgrounds")
        rng = np.random.default_rng(seed)
        for i in range(25):
            yield compose(frame, patches, rng, i)

    cv2.setNumThreads(1)
    cache(
        ROOT,
        extractor(BASE),
        [(p, lab, "cutout") for p, lab, _ in backgrounds],
        "patches",
        augment,
        False,
        location=CACHE,
    )


if __name__ == "__main__":
    generate()
