"""A crop supplies pixels for a fresh decode, never a predicted observation."""
import numpy as np
import pytest

from custom_vision.tag_recovery import TagRecovery


def marker(key=7, center=(320, 180), side=40, hamming=0):
    x, y = center
    return dict(id=key, center=list(center), hamming=hamming, decision_margin=60,
                corners=[[x+a*side/2, y+b*side/2] for a, b in [(-1,-1),(1,-1),(1,1),(-1,1)]])


def unexpected(_):
    pytest.fail("No extra detection was due")


@pytest.fixture
def seed():
    image = np.zeros((720, 1280), np.uint8)
    state = TagRecovery()
    assert state.update(image, [marker()], unexpected, 0) == (0, 0)
    return state, image


def test_full_resolution_retry_uses_original_image_coordinates(seed):
    state, image = seed
    results = [marker(key=12, center=(700, 535))]
    def decode(crop):
        assert crop.shape == (108, 108)
        assert np.shares_memory(crop, image)
        return [marker(center=(55, 57))]
    assert state.update(image, results, decode, .033) == (1, 1)
    assert results == [marker(center=(321,183)), marker(key=12, center=(700,535))]
    assert state.update(image, results, unexpected, .066) == (0, 0)


@pytest.mark.parametrize("candidate", [[], [marker(key=8, center=(54,54))],
                          [marker(center=(54,54), hamming=1)], [marker(center=(54,54), side=12)],
                          [marker(center=(20,54))], [marker(center=(54,54))]*2])
def test_missing_wrong_corrected_clipped_and_ambiguous_candidates_are_not_emitted(seed, candidate):
    state, image = seed
    results = []
    assert state.update(image, results, lambda _: candidate, .03) == (1, 0)
    assert results == []


def test_expiry_shape_change_and_time_budget(seed):
    state, image = seed
    assert state.update(image, [], unexpected, .03, allow=False) == (0, 0)
    assert state.update(image, [], lambda _: [], .06) == (1, 0)
    assert state.update(image, [], unexpected, .09) == (0, 0)
    state.update(image, [marker()], unexpected, 1)
    assert state.update(image, [], unexpected, 1.13) == (0, 0)
    state.update(image, [marker()], unexpected, 2)
    assert state.update(image[:480], [], unexpected, 2.01) == (0, 0)


def test_recovery_is_limited_to_one_crop_and_can_handle_near_edge():
    state = TagRecovery()
    image = np.zeros((720, 1280), np.uint8)
    near = marker(1, (39, 28))
    state.update(image, [near, marker(2), marker(3)], unexpected, 0)
    calls, results = [], []
    def decode(crop):
        calls.append(crop.shape)
        return [marker(1, (38, 27)), marker(2, (39, 28))]
    assert state.update(image, results, decode, .025) == (1, 1)
    assert calls == [(82, 93)]
    assert results == [marker(1, (38, 27))]


@pytest.mark.parametrize("expected", [[1, 2], []])
def test_bench_reports_missing_wrong_and_duplicate_ids_separately(expected):
    from custom_vision.profile_camera import Samples
    samples = Samples(warmup=1, expected_tags=expected)
    for i, ids in enumerate(([99], [1, 2], [2, 2, 3], [])):
        samples.publish(dict(frame_id=i, type='apriltag', capture_monotonic_us=i * 1000,
                             detections=[dict(id=j, pose_valid=True, reprojection_error_px=.25) for j in ids],
                             native_timings={'pose_ms': 1.2, 'recovered_tags': 1}))
    report = samples.report()
    tags = report['tags']
    assert tags['frames_per_id'] == {1: 1, 2: 2, 3: 1}
    assert tags['expected_observations'] == len(expected) * 3
    assert tags['correct_ids'] == (3 if expected else 0)
    assert tags['missing_ids'] == (3 if expected else 0)
    assert tags['unexpected_ids'] == (1 if expected else 4)
    assert tags['duplicate_ids'] == 1 and tags['exact_frames'] == 1
    assert tags['valid_3d_poses'] == 5
    assert tags['reprojection_error_px']['p95'] == .25
    assert tags['recovery']['recovered_tags'] == 3
    assert report['timing']['tag_pose_ms']['p95'] == 1.2


def test_recovery_every_tag36h11_id_and_rotation():
    """The fast path must preserve clean decodes and reject a flipped data bit."""
    from pathlib import Path
    import cv2
    from custom_vision.apriltags import AprilTagPipeline

    root = Path(__file__).resolve().parents[1]
    if not (root / "build/pupil/libapriltag.so").is_file():
        pytest.skip("Requires the checksum-pinned Pupil build")
    family = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    cfg = dict(mode="2d", optimized_pupil=True, quad_decimate=2, threads=5,
               max_hamming=0, min_decision_margin=30)
    base = AprilTagPipeline(cfg)
    retry = AprilTagPipeline(dict(cfg, recover_tags=True))
    plain_hits = extra = adaptive = 0
    frame = np.full((160, 160), 255, dtype=np.uint8)
    try:
        for tag_id in range(len(family.bytesList)):
            tile = cv2.aruco.generateImageMarker(family, tag_id, 64)
            for turns in range(4):
                frame[48:112, 48:112] = np.rot90(tile, turns)
                expected = base.process(frame)
                assert [r["id"] for r in expected] == [tag_id]
                assert retry.process(frame) == expected
            # The previous frame held this ID. Never return it just because
            # a new quad occupies its old center and differs by one bit.
            y, x = divmod(tag_id % 36, 6)
            frame[56 + 8*y:64 + 8*y, 56 + 8*x:64 + 8*x] ^= 255
            assert retry.process(frame) == []
            frame[48:112, 48:112] = tile
            soft = cv2.GaussianBlur(frame, (25, 25), 3.9)
            old = base.process(soft)
            new = retry.process(soft)
            assert [r["id"] for r in new] in ([], [tag_id])
            assert not old or new == old
            assert all(d["hamming"] == 0 and d["decision_margin"] >= 30 for d in new)
            plain_hits += len(old)
            extra += len(new) - len(old)
            adaptive += retry.last_timings["adaptive_matches"]
        print(f"Family sweep, blurred tags: {plain_hits} baseline, {extra} extra, {adaptive} adaptive candidates")
        assert adaptive > 0 and extra > 0
    finally:
        base.close()
        retry.close()
