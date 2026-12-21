"""Opt-in JetPack checks on an installed kit, with no camera or NT access."""
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor

import cv2
import numpy as np
import pytest

from custom_vision.apriltags import AprilTagPipeline
from custom_vision.config import load_config
from custom_vision.objects import ObjectPipeline, letterbox

ROOT = Path(__file__).resolve().parents[1]
config = ROOT / "config/jetson-brio.yaml"


def targets(height):
    # A strided color image exercises the handoff to mapped input storage.
    for level in (0, 114, 255):
        yield np.full((height, 1280, 3), level, np.uint8)
    rng = np.random.default_rng(1086)
    yield rng.integers(0, 256, (height, 2560, 3), dtype=np.uint8)[:, ::2]
    for path in sorted((ROOT / "data/public-fuel/images/val").glob("*.jpg")):
        yield cv2.resize(cv2.imread(str(path)), (1280, height))


@pytest.mark.parametrize("height", [720, 800])
def test_cuda_graph_matches_raw_regular_engine_across_thread_handoff_and_shape_changes(height):
    pytest.importorskip("tensorrt")
    if not (ROOT / "build/cuda_preprocess.so").is_file() or not (ROOT / "models/fuel-512/best.engine").is_file():
        pytest.skip("Build the Jetson kernel and local FUEL engine first")
    settings = load_config(config)["pipelines"][1]["settings"]
    detector = ObjectPipeline(dict(settings, cuda_preprocess=True, group_fuel=True, refine_small_fuel=True),
                              camera=dict(width=1280, height=height))
    try:
        # The application constructs the engine on the main thread and processes
        # the shared camera on a worker. Compare every proposal, before filtering.
        with ThreadPoolExecutor(max_workers=1) as worker:
            model = detector._model
            for frame in targets(height):
                padded, _ = letterbox(frame, detector.input_size)
                packed = detector._rgb_packer.pack(padded)
                expected = worker.submit(model.infer, packed).result()
                actual = worker.submit(model.infer, frame, preprocess=True).result()
                np.testing.assert_array_equal(actual, expected)
                # Switch to the crop graph and back on the same engine.
                tiles = worker.submit(model.infer, padded, preprocess=True).result()
                np.testing.assert_array_equal(tiles, expected)
            with pytest.raises(ValueError):
                worker.submit(model.infer, frame[:20], preprocess=True).result()
            for current, active in [(frame, True), (frame[:480], False), (frame, True)]:
                worker.submit(detector.process, current).result()
                assert detector.last_timings.get("cuda_preprocess", False) is active
        detector.close()
        with pytest.raises(RuntimeError, match="closed"):
            model.infer(frame, preprocess=True)
    finally:
        detector.close()


@pytest.mark.parametrize("height, mono", [(720, False), (800, False), (720, True), (800, True)])
def test_pinned_pupil_preserves_all_ids_corners_margins_and_pose(height, mono):
    if not (ROOT / "build/pupil/libapriltag.so").is_file():
        pytest.skip("Build the local Pupil library first")
    settings = load_config(config)["pipelines"][0]["settings"]
    synthetic = dict(width=1280, height=height, camera_matrix=[[810,0,640],[0,810,height/2],[0,0,1]],
                     dist_coeffs=[0,0,0,0,0])
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    for mode in ("2d", "3d"):
        ordinary, fast = [AprilTagPipeline(dict(settings, optimized_pupil=enabled, mode=mode,
                                                       batch_pose=enabled, recover_tags=enabled), synthetic)
                          for enabled in (False, True)]
        try:
            hits = 0
            for n in range(32):
                image = np.full((height,1280,3), 190, dtype=np.uint8)
                for j in range(n % 4):
                    size = [32, 56, 92, 160, 260][(n+j) % 5]
                    tag = cv2.aruco.generateImageMarker(dictionary, 3*n+j, size)
                    x = 35+395*j
                    image[210:210+size, x:x+size] = np.rot90(tag, n//4 % 4)[:, :, None]
                if n % 5 == 0:
                    image = cv2.GaussianBlur(image, (7,7), 1.8)
                if mono:
                    image = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
                ref = ordinary.process(image)
                hits += len(ref)
                actual = fast.process(image)
                assert len(actual) == len(ref)
                for found, expected in zip(actual, ref):
                    assert found.keys() == expected.keys()
                    for key, value in expected.items():
                        if key in ("decision_margin", "id", "corners", "center", "hamming"):
                            assert found[key] == value
                        elif isinstance(value, (list, float)):
                            np.testing.assert_allclose(found[key], value, rtol=1e-7, atol=1e-7, err_msg=key)
                        else:
                            assert found[key] == value
            assert hits > 20
        finally:
            ordinary.close()
            fast.close()


def test_pinned_pupil_restart_and_worker_pool():
    if not (ROOT / "build/pupil/libapriltag.so").is_file():
        pytest.skip("Build the local Pupil library first")
    image = np.full((250, 381), 231, np.uint8)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    image[30:190, 70:230] = cv2.aruco.generateImageMarker(dictionary, 73, 160)
    for i in range(30):
        n = i % 6 + 1
        detector = AprilTagPipeline(dict(threads=n, mode="2d", optimized_pupil=True,
                                          recover_tags=True, quad_decimate=2))
        try:
            assert detector.effective_threads == n
            assert [d['id'] for d in detector.process(image)] == [73]
            assert detector.process(np.full_like(image, 0)) == []
            assert detector.process(image[:130, :130]) == []
        finally:
            detector.close()
