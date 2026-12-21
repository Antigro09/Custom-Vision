"""Synthetic FUEL + robot boxes through the actual runtime and both NT packets."""

import json
import time
from copy import deepcopy
from types import SimpleNamespace

import pytest
from test_pickup import CFG, eyes
from test_publisher import Instance, Topic

from custom_vision import app, java_stream
from custom_vision.objects import ObjectPipeline
from custom_vision.pickup import BLOCKED
from custom_vision.stereo import Pair

FUEL = {
    "class_id": 0,
    "label": "fuel",
    "confidence": 0.52,
    "bbox_xyxy": [145, 145, 175, 175],
}
# Same center and greater confidence. An unfiltered stereo search sees two
# competing left anchors, and Java's pixel-only fallback would pick the robot.
ROBOT = {
    "class_id": 1,
    "label": "robot",
    "confidence": 0.99,
    "bbox_xyxy": [90, 90, 230, 230],
}


class RawTopic(Topic):
    def publish(self, kind, options):
        assert kind == "raw"
        return self


class Table(Instance):
    def getRawTopic(self, key):
        return self.topics.setdefault(key, RawTopic())


def setup_camera(monkeypatch, mode, labels=None):
    cfg = deepcopy(CFG)
    cfg["settings"] = {"backend": "opencv_onnx", "labels": labels or ["fuel", "robot"]}
    if mode == "pixels":
        for key in ("geometry", "calibration_data", "robot_to_camera"):
            del cfg[key]
        cfg["pickup"] = {"mode": "pixels", "label": "fuel"}
    if mode == "plane":
        del cfg["pickup"], cfg["camera"]["stereo"]

    def detector(settings, *args):
        if settings.get("backend") == "opencv_onnx":
            return SimpleNamespace()
        return ObjectPipeline(settings, *args)  # Keep real right-eye correspondences.

    monkeypatch.setattr("custom_vision.objects.ObjectPipeline", detector)
    runtime = app.Runtime(
        {
            "pipelines": [cfg],
            "networktables": {
                "enabled": False,
                "java_stream": True,
                "result_period_ms": 10000,
            },
            "dashboard": {"enabled": False},
        }
    )
    table = Table(None)
    runtime.publisher.instance = table
    geometry = next(iter(runtime.groups.values()))[0][1].geometry
    return cfg, runtime, geometry, table.topics


def emit(camera, detections, frame_id=1):
    cfg, runtime, geometry, topics = camera
    frame = eyes()
    stamp = time.monotonic()
    pair = Pair(frame.left, frame.right, stamp)
    result = geometry.enrich(detections, frame.left.shape, stamp, pair=pair)
    extras = {"objects": result["objects"], "frame_size": [320, 240]}
    if cfg.get("pickup", {}).get("mode") == "metric":
        extras["_depth"] = (BLOCKED, [(1.0, 0.2, 0.35)])
    runtime.emit(
        cfg, frame_id, stamp, result["detections"], frame=frame.left, extras=extras
    )
    values = {key: topic.value for key, topic in topics.items()}
    values["result"] = json.loads(values["result"])
    return values


@pytest.mark.parametrize("mode", ["pixels", "plane", "metric"])
def test_robot_is_visible_but_never_wins_a_pickup_or_blocks_a_correspondence(
    monkeypatch, mode
):
    camera = setup_camera(monkeypatch, mode)
    values = emit(camera, [ROBOT, FUEL])
    result = values["result"]
    assert "_joint_fuel" not in result
    assert [d["label"] for d in result["detections"]] == ["robot", "fuel"]
    assert result["detections"][0]["robot_relative"] == {
        "valid": False,
        "invalid_reason": "non_pickup_class",
    }
    assert values["has_target"] and values["count"] == 1
    assert values["target_valid"] == (mode != "pixels")
    raw = values["camera_v1"]
    assert java_stream.HEADER.unpack_from(raw)[-4] == 1
    offset = java_stream.HEADER.size + 1 + len(result["pipeline"])
    obj = java_stream.OBJECT.unpack_from(raw, offset)
    assert obj[0] == 0 and b"fuel" in raw and b"robot" not in raw
    if mode != "pixels":
        (target,) = result["objects"]["targets"]
        assert target["label"] == "fuel" and target["detection_index"] == 1
        assert (
            values["object_track_ids"]
            == [target["track_id"]]
            == [values["selected_track_id"]]
        )
        assert (
            obj[-1] & 8
        )  # camera_v1 remapped original detection 1 to index 0 and kept selection.
    if mode != "plane":
        assert values["pickup_v1"][10:13] == [
            1,
            int(mode == "metric"),
            int(mode == "metric"),
        ]

    # Robot-only frames must clear even sampled topics and preserve depth hazards.
    cleared = emit(camera, [ROBOT], frame_id=2)
    assert len(cleared["result"]["detections"]) == 1
    assert not cleared["has_target"] and cleared["count"] == 0
    assert not cleared["target_valid"] and not cleared["object_track_ids"]
    assert cleared["selected_track_id"] == 0 and not cleared["selected_target_robot"]
    assert cleared["approach_robot_xy"] == []
    assert java_stream.HEADER.unpack_from(cleared["camera_v1"])[-4] == 0
    if mode != "plane":
        assert cleared["pickup_v1"][10:12] == [0, 0]
    if mode == "metric":
        assert cleared["pickup_v1"][7] == BLOCKED and cleared["pickup_v1"][12] == 1


def test_existing_non_joint_labels_have_no_implicit_filter(monkeypatch):
    values = emit(setup_camera(monkeypatch, "plane", ["piece", "robot"]), [ROBOT])
    assert values["has_target"] and values["target_valid"]
    assert b"robot" in values["camera_v1"]


def test_cluster_and_many_single_balls_survive_filtering(monkeypatch):
    camera = setup_camera(monkeypatch, "pixels")
    singles = [dict(FUEL, bbox_xyxy=[x, 20, x + 4, 24]) for x in range(10, 210, 5)]
    values = emit(camera, [ROBOT, *singles, dict(FUEL, ball_count=17)])
    assert values["count"] == values["pickup_v1"][10] == 41
    raw = values["camera_v1"]
    assert raw.startswith(b"CV02") and b"robot" not in raw
    assert java_stream.OBJECT_COUNT.unpack_from(raw, java_stream.HEADER.size) == (41,)
    assert java_stream.OBJECT_COUNT.unpack_from(
        raw, len(raw) - java_stream.OBJECT_COUNT.size
    ) == (17,)
