import json

import numpy as np
import pytest

from scripts.stage_v8 import stage
from scripts.train_occlusion import occlude, variants


def test_clip_and_relabel():
    im = np.ones((64, 96, 3), np.uint8) * 250
    boxes = [[15, 12, 42, 30], [30, 20, 72, 50]]
    image, updated = occlude(im, boxes, 0, 37)
    assert updated == [[37, 12, 42, 30], [37, 20, 72, 50]] and np.all(
        image[:, :36] < 100
    )
    assert occlude(im, boxes, 1, 30)[1] == [[30, 30, 72, 50]]
    assert occlude(im, boxes, 2, 30)[1] == [[15, 12, 30, 30]]
    assert occlude(im, boxes, 3, 19)[1] == [[15, 12, 42, 19]]
    assert np.all(im == 250)
    with pytest.raises(ValueError):
        occlude(im, boxes, 1, 64)


def test_view_repeatable():
    im = np.zeros((240, 320, 3), np.uint8)
    args = (im, [[65, 60, 140, 170]], 1086)
    a = list(variants(*args))
    assert len(a) == 8
    for (x, b), (y, c) in zip(a, variants(*args), strict=True):
        assert np.array_equal(x, y)
        np.testing.assert_equal(b, c)
        assert all(
            0 <= l < r <= x.shape[1] and 0 <= t < u <= x.shape[0] for l, t, r, u in b
        )


def test_refuse_unverified_model(tmp_path):
    p = tmp_path / "wrong.onnx"
    p.write_bytes(b"bad")
    p.with_suffix(".json").write_text(json.dumps({}))
    with pytest.raises(ValueError):
        stage(p, tmp_path / "staged")
    assert not (tmp_path / "staged").exists()
