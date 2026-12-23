"""Synthetic cross-repository test. No hardware, networking, actuation or real calibration."""
import argparse
import json
from pathlib import Path


def fixture():
    import numpy as np
    from custom_vision.oak import OakFrame
    from custom_vision.oak_depth import annotate_depth
    from custom_vision.object_geometry import ObjectGeometry
    from custom_vision.pickup import DepthWatch, UNKNOWN
    from custom_vision.publisher import wire_packet
    from custom_vision.robot_depth import attach_faces
    from tools.benchmark_decisions import fixture_request
    from tools.traffic_replay import frame

    k = [[800., 0., 640.], [0., 800., 360.], [0., 0., 1.]]
    cal = dict(width=1280, height=720, camera_matrix=k, dist_coeffs=[0.]*5)
    mount = dict(translation_m=[0., 0., .275], rotation_rpy_deg=[0., 0., 0.])
    settings = dict(min_depth_m=.25, max_depth_m=6., binding=dict(camera_matrix=k),
                    depth_floor_std_m=.012, depth_std_per_m2=.006,
                    surface_offset_m=0., height_tolerance_m=.065)
    camera = dict(backend="depthai", oak=settings)
    geometry = ObjectGeometry(dict(anchor="bbox_center", target_height_m=.075), cal, mount, joint_fuel=True)
    geometry.configure_oak(camera)
    watch = DepthWatch(dict(camera=camera, calibration_data=cal, robot_to_camera=mount,
                            pickup=dict(depth_backend="depthai", minimum_coverage=.35, stop_x_m=1.1,
                                        half_width_m=.6, obstacle_height_m=.21)))
    mm = np.zeros((720, 1280), np.uint16)
    mm[420:460, 540:580] = 2000
    mm[240:380, 720:960] = 2000
    records = []
    for seq in (1, 2):
        t = 900_000 + 50_000 * seq
        pair = OakFrame(t/1e6, 12., 2., seq, mm, np.array(k))
        hits = [dict(label="fuel", class_id=0, bbox_xyxy=[540, 420, 580, 460], confidence=.93),
                dict(label="robot", class_id=1, bbox_xyxy=[720, 240, 960, 380], confidence=.9,
                     robot_track_id=4, temporal_recovery=False)]
        if watch.observe(pair)[0] != UNKNOWN:
            raise ValueError("The sparse fixture must never imply an open driving corridor")
        result = geometry.enrich(hits, (720, 1280, 3), pair.captured_s, pair=pair)
        detections = result["detections"]
        attach_faces(detections, watch.candidates)
        stats = annotate_depth(detections, pair, settings)
        p = frame(seq, t, detections)
        p.update(pipeline="intake_objects", frame_size=[1280, 720], objects=result["objects"], oak=stats)
        records.append(wire_packet(p))
    return dict(records=records, request=fixture_request())


def verify(sample):
    from frc_world_model.vision_inbox import VisionInbox, VisionReceipt, VisionSource, decode_coherent
    from frc_world_model.traffic import TrafficShadow

    source = VisionSource("/CustomVision/jetson-objects", "intake_objects", "object")
    inbox = VisionInbox([source], now_ns=lambda: 100, map_capture=lambda _, t: t)
    inbox.connection(True, 1, now_ns=1)
    try:
        for seq, p in enumerate(sample["records"], 1):
            receipt = VisionReceipt(source, json.dumps(p, allow_nan=False), 10 * seq, seq, 1)
            packet = decode_coherent(receipt)
            targets = packet["objects"]["targets"]
            if (len(targets) != 1 or targets[0]["method"] != "oak_aligned_depth"
                    or "disparity_px" in targets[0] or targets[0]["label"] != "fuel"
                    or targets[0]["translation_m"] != [2., .2, .075]):
                raise ValueError("Wrong synthetic FUEL coordinates or ranging method")
            inbox.offer(receipt)
            inbox.process()
        request = sample["request"]
        entry = inbox.trace_for_request(request, traffic_source=source)["observations"][0]
        tracks = TrafficShadow(source).update(request["prediction_request"], entry)
        # The replay's capture-time pose is (1, 2, 0). Check each coordinate
        # frame independently so a double transform cannot pass this test.
        x, y = entry["traffic_detections"][0]["robot_observation"]["face_xy_m"]
        if abs(x-2.) > .002 or abs(y+.5) > .002:
            raise ValueError("Wrong robot-relative face")
        if (len(tracks) != 1 or abs(tracks[0].face[0]-3.) > .002 or abs(tracks[0].face[1]-1.5) > .002):
            raise ValueError("Wrong field-relative face")
        print("Synthetic OAK bridge passed. Local FUEL (2.0, 0.2, 0.075) m,"
              " local robot face (2.0, -0.5) m, field face (3.0, 1.5) m.")
    finally:
        inbox.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    files = parser.add_mutually_exclusive_group()
    files.add_argument("--save", type=Path, help="Save the generated test for a second offline receiver")
    files.add_argument("--verify", type=Path, help="Read the generated test on the destination")
    args = parser.parse_args()
    sample = json.loads(args.verify.read_text()) if args.verify else fixture()
    verify(sample)
    if args.save:
        with args.save.open("x") as out:
            json.dump(sample, out, allow_nan=False)
