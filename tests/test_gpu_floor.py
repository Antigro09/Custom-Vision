"""Test lifecycle against fake sysfs files. No device or privilege required."""

import sys

import pytest

pytestmark = pytest.mark.skipif(sys.platform == "win32", reason="Linux helper")


@pytest.fixture
def controls(tmp_path):
    from scripts.jetson_gpu_floor import guard

    zone = tmp_path / "thermal_zone0"
    zone.mkdir()
    (zone / "type").write_text("gpu-thermal")
    (zone / "temp").write_text("42000")
    (tmp_path / "available_frequencies").write_text("306 714 1020")
    (tmp_path / "max_freq").write_text("1020")
    floor = tmp_path / "min_freq"
    floor.write_text("306")
    return floor, zone / "temp", lambda freq, wait: guard(freq, wait, tmp_path, tmp_path)


@pytest.mark.parametrize("event", ["stop", "hot", "external", "error", "power"])
def test_lease(controls, event):
    floor, temp, guard = controls

    def wait(ms):
        if ms == 0:
            return False
        assert int(floor.read_text()) == 1020
        if event == "hot":
            temp.write_text("75000")
        elif event == "external":
            floor.write_text("714")
        elif event == "error":
            raise OSError("failed measurement")
        elif event == "power":
            (floor.parent / "max_freq").write_text("714")
        return event == "stop"

    if event == "error":
        with pytest.raises(OSError):
            guard(1020, wait)
    else:
        guard(1020, wait)
    assert int(floor.read_text()) == (714 if event == "external" else 306)


def test_no_write_for_unsupported_or_exited_or_hot(controls):
    floor, temp, guard = controls
    with pytest.raises(ValueError):
        guard(1100, lambda _: True)
    guard(714, lambda _: True)
    temp.write_text("82000")
    guard(714, lambda _: False)
    assert floor.read_text() == "306"


def test_gpu_stats_use_dashboard_gpu_column(tmp_path):
    from scripts.jetson_gpu_report import window

    samples = tmp_path / "window.csv"
    csv = (
        "pipeline,age_ms,frame_id,reader_skips_total,gpu_step_ms,detections,latency_ms,detector_ms\n"
        "intake_objects,60,1,1,3,0,12,10\n"
        "intake_objects,27,2,1,5,1,14,12\n"
    )
    samples.write_text(csv)
    assert window(samples)["ms_p50_95_99"]["gpu_step_ms"][0] == 4
    samples.write_text(csv.replace(",3,0,", ",,0,"))
    with pytest.raises(ValueError):
        window(samples)
