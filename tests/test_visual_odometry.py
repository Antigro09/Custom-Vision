"""Deterministic stereo room, raw image pairs. No camera or trained network."""
import numpy as np
import pytest

from custom_vision.pickup import DepthWatch
from custom_vision.stereo import Pair

from scripts.render_stereo import CFG, W, H, render


@pytest.mark.parametrize("x,y,yaw", [(.050, 0., 0.), (0., .04, 0.), (.025, -.028, .034),
                                     (0., 0., -.04), (0., 0., 0.)])
def test_real_matching_and_mount_conjugation(x, y, yaw):
    watch = DepthWatch(CFG)
    watch.observe(render(0, 0, 0, 1.))
    assert watch.last_motion is None
    watch.observe(render(x, y, yaw, 1.05))
    step = watch.last_motion
    assert step is not None, watch.motion.status
    assert step["from_us"] == 1_000_000
    assert step["inliers"] >= 18
    np.testing.assert_allclose(step["delta"][:2], [x, y], atol=.012)
    assert abs(step["delta"][2]-yaw) < .006


def test_motion_is_optional_and_does_not_change_obstacle_results():
    a = DepthWatch(CFG)
    b = DepthWatch(dict(CFG, pickup=dict(CFG["pickup"], visual_odometry=False)))
    for i in range(3):
        pair = render(i*.03, 0, .02*i, 1+i*.04)
        assert a.observe(pair) == b.observe(pair)
    assert a.last_motion is not None and b.last_motion is None


def test_blank_jump_blocked_skipped_and_discontinuous_inputs_never_reuse_motion():
    watch = DepthWatch(CFG)
    watch.observe(render(0, 0, 0, 1.))
    watch.observe(render(.03, 0, 0, 1.04))
    assert watch.last_motion is not None
    watch.observe(render(.03, 0, 0, 1.05))
    assert watch.motion.status == "skipped" and watch.last_motion is None
    watch.observe(render(.06, 0, 0, 1.35))
    assert watch.motion.status == "time_gap" and watch.last_motion is None
    blank = np.zeros((H, W, 3), np.uint8)
    watch.observe(Pair(blank, blank, 1.40))
    assert watch.last_motion is None and watch.motion.previous is None
    watch.observe(render(.02, 0, 0, 1.45))
    assert watch.last_motion is None
    watch.observe(render(0, 0, 0, 1.50, forward_wall=.82))
    assert watch.last_motion is None and watch.motion.status == "blocked"
    watch.observe(render(0, 0, 0, 1.55))
    assert watch.last_motion is None
    watch.observe(render(.04, .0, 0, 1.54))
    assert watch.last_motion is None
