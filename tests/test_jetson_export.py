import copy

import pytest

from deploy.jetson.parity import compare


def reference():
    return dict(model_sha256="model",threshold=.5,iou=.5,synthetic_negatives={},validation={},
                validation_cases=[dict(id="13",tp_fp_fn=[2,0,0],image_wh=[160,120],
                    boxes_xyxy=[[20,30,40,50],[41,31,61,51]],scores=[.95,.91])])


def test_match_specific_centers_even_if_prediction_order_changes():
    a = reference()
    b = dict(copy.deepcopy(a),runtime="TensorRT on device",engine_sha256="engine")
    boxes = b["validation_cases"][0]["boxes_xyxy"]
    boxes.reverse()
    assert compare(a,b) == (1.,0.)
    boxes[0] = [42,31,62,51]
    iou, center = compare(a,b)
    assert .9 < iou < 1 and center == 1.
    # Counts alone would miss this disparity-affecting regression.
    boxes[0] = [47,31,67,51]
    with pytest.raises(ValueError,match="box shift"):
        compare(a,b)
    boxes[0][0] = float("nan")
    with pytest.raises(ValueError,match="geometry"):
        compare(a,b)


def test_no_reused_boxes_or_mixed_models():
    a = reference()
    b = dict(copy.deepcopy(a),runtime="TensorRT on device",engine_sha256="engine")
    row = b["validation_cases"][0]
    row["boxes_xyxy"][1] = row["boxes_xyxy"][0]
    with pytest.raises(ValueError,match="box shift"):
        compare(a,b)
    b["model_sha256"]="other"
    with pytest.raises(ValueError,match="Profile"):
        compare(a,b)


def test_package_has_reproducible_headers(tmp_path,monkeypatch):
    import tarfile
    from deploy.jetson import package

    def tiny_stage(folder):
        (folder/"run.sh").write_text("#!/bin/sh\n")
        (folder/"readme").write_text("fixture")
    monkeypatch.setattr(package,"stage",tiny_stage)
    archives=[]
    for name in ("first","second"):
        parent=tmp_path/name
        package.package(parent)
        path=parent/(package.NAME+".tar.gz")
        assert path.read_bytes()[4:8]==bytes(4)
        archives.append(path.read_bytes())
        with tarfile.open(path) as tar:
            assert tar.getmember(package.NAME+"/run.sh").mode==0o755
            assert tar.getmember(package.NAME+"/readme").mode==0o644
            assert all(info.mtime==0 for info in tar)
    assert archives[0]==archives[1]


def test_dense_parity_is_one_to_one_and_optimal():
    import itertools
    import random
    from deploy.jetson.parity import assignment
    rng = random.Random(1086)
    for n in range(7):
        costs = [[rng.random() for _ in range(n)] for _ in range(n)]
        def score(order):
            return sum(costs[i][j] for i, j in enumerate(order))
        assert score(assignment(costs)) == pytest.approx(max(map(score, itertools.permutations(range(n)))))
    a = reference()
    a["validation_cases"][0].update(tp_fp_fn=[100, 0, 0], scores=[.93]*100,
                                    boxes_xyxy=[[x, 1, x+1, 10] for x in range(100)])
    b = dict(copy.deepcopy(a), runtime="TensorRT on device", engine_sha256="engine")
    b["validation_cases"][0]["boxes_xyxy"].reverse()
    assert compare(a, b) == (1., 0.)
