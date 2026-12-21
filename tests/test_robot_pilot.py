"""Synthetic fixtures only. The public archives and model are never needed for CI."""

import hashlib
import json
import zipfile
from collections import Counter

import cv2
import numpy as np
import pytest
import yaml

from scripts import prepare_robot_pilot as pilot
from scripts.audit_robot_pilot import audit


def test_box_policy():
    row = "1 0.25 0.25 0.5 0.5"
    assert pilot.robot_boxes(f"0 0 0 1 1\n{row}\n{row}\n2 0 0 1 1") == [
        (0.0, 0.0, 0.5, 0.5)
    ]
    assert pilot.robot_boxes("3 .5 .5 .7 .7") == []
    for bad in ("1 inf .2 .3 .4", "1 1 1 .4 .1", "1 .2 .5 0 .3", "1 0.3"):
        with pytest.raises(ValueError):
            pilot.robot_boxes(bad)


def test_archive_and_split(tmp_path):
    # Both arms from one event must remain together. A duplicate of an evaluation
    # frame in another archive is removed before training.
    def jpeg(seed):
        pixels = np.random.default_rng(seed).integers(
            0, 256, (80, 105, 3), dtype=np.uint8
        )
        return cv2.imencode(".jpg", pixels)[1].tobytes()

    def put(z, key, seed, text="1 0.5 0.5 0.6 0.3"):
        z.writestr("train/images/" + key + ".jpg", jpeg(seed))
        z.writestr("train/labels/" + key + ".txt", text)

    pz, nz = tmp_path / "p.zip", tmp_path / "n.zip"
    with zipfile.ZipFile(pz, "w") as p, zipfile.ZipFile(nz, "w") as n:
        put(p, "hz_2026casnd_qm1_f000012", 1)
        put(p, "mv_2026casnd_qm1_corner_right_f000015", 2)
        put(p, "hz_2026utwv_qm12_f000025", 3)
        put(p, "hz_2026cur_qm4_f000004", 4)
        put(p, "aug_comb_1", 11)
        put(n, "image0.rf.a", 3)
        put(n, "image1.rf.a", 6)
        put(n, "image1.rf.b", 7)
        put(n, "image2.rf.b", 8, "0 0.5 0.5 0.1 0.1")
        put(n, "image3.rf.c", 9, "1 .2 .2 .2 .2\n" * 4)
    with pytest.raises(ValueError, match="checksum"):
        pilot.checked(pz, "0" * 64)
    stats = Counter()
    out = tmp_path / "dataset"
    with (
        pilot.checked(pz, hashlib.sha256(pz.read_bytes()).hexdigest()) as p,
        zipfile.ZipFile(nz) as n,
    ):
        items = pilot.inputs(p, n, stats)
        pilot.prepare(items, p, n, out, stats)
        with pytest.raises(FileExistsError):
            pilot.prepare(items, p, n, out, stats)
    summary = json.loads((out / "summary.json").read_text())
    assert summary["test"]["images"] == 2 and summary["val"]["images"] == 1
    assert summary["train"]["sources"] == {"hz": 1, "notes": 1}
    assert stats == Counter(no_robot=1, possible_mosaic=1, duplicate=1, variant=1)
    assert yaml.safe_load((out / "robot.yaml").read_text())["names"] == {0: "robot"}
    assert audit(out)["images"] == 5
    (out / "labels/train/extra.txt").write_text("")
    with pytest.raises(ValueError, match="unexpected"):
        audit(out)


def test_manual_scoring_and_overlap(tmp_path):
    from types import SimpleNamespace

    from scripts.evaluate_robot_pilot import read_examples, score

    (tmp_path / "images").mkdir()
    (tmp_path / "labels").mkdir()
    rows = ["name,sha256,label_count"]
    pilot_image = None
    for idx, label in enumerate(["0 .5 .5 .5 .5", ""]):
        image = np.random.default_rng(idx).integers(
            0, 256, (100, 100, 3), dtype=np.uint8
        )
        path = tmp_path / "images" / f"sample{idx}.jpg"
        assert cv2.imwrite(str(path), image)
        pilot_image = pilot.fingerprint(cv2.imread(str(path)))
        (tmp_path / "labels" / f"sample{idx}.txt").write_text(label)
        rows.append(
            f"{path.name},{hashlib.sha256(path.read_bytes()).hexdigest()},{int(bool(label))}"
        )
    (tmp_path / "manifest.csv").write_text("\n".join(rows))
    with pytest.raises(ValueError, match="overlap"):
        read_examples(tmp_path, [{"phash": f"{pilot_image:x}"}])
    examples = read_examples(tmp_path, [{"phash": "0"}])

    def predict(_path, **kwargs):
        assert kwargs["conf"] == 0.25 and kwargs["device"] == "cpu"
        boxes = SimpleNamespace(
            conf=np.asarray([0.7]), xyxyn=np.asarray([[0.25, 0.25, 0.75, 0.75]])
        )
        return [SimpleNamespace(boxes=boxes)]

    result = score(examples, SimpleNamespace(predict=predict))
    assert (result["tp"], result["fp"], result["fn"]) == (1, 1, 0)
    assert result["negatives"] == result["negatives_with_detections"] == 1


def test_finalizer_guards(monkeypatch):
    import logging
    import os

    from scripts import score_robot_run as run

    run.check_epoch(list(range(1, 17)), False)
    run.check_epoch([1, 2], True)
    with pytest.raises(ValueError, match="incomplete"):
        run.check_epoch([1, 2], False)
    with pytest.raises(ValueError, match="invalid"):
        run.check_epoch([1, 3], True)

    monitor = run.NmsLimit()
    monitor.emit(
        logging.LogRecord(
            "example", logging.WARNING, "", 0, "NMS time limit exceeded", (), None
        )
    )
    assert monitor.exceeded
    times = iter([4, 20])
    monkeypatch.setattr(run.time, "monotonic", lambda: next(times))
    with pytest.raises(TimeoutError):
        run.wait(os.getpid(), 5)


def test_robot_recall_uses_pixel_aspect_and_counts_each_robot_once():
    from scripts.robot_box_report import Recall

    stats = Recall()
    small = (0, 0, 0.05, 0.05)
    tall = (0.5, 0.2, 0.7, 1)
    preds = [{"bbox_xyxy": small, "confidence": c} for c in (0.8, 0.9)]
    stats.add(1600, 800, [small, tall], preds)
    stats.add(1600, 800, [], preds[:1])
    assert stats.images == 2 and stats.fp == 2
    assert stats.counts["wide"] == stats.counts["small"] == {"matched": 1, "boxes": 1}
    assert stats.counts["tall"] == stats.counts["large"] == {"matched": 0, "boxes": 1}
    with pytest.raises(ValueError):
        stats.add(640, 480, [(0, 0, 0, 0)], [])
