#!/usr/bin/env python3
"""Regenerate small, synthetic wire examples for the independent Java receiver."""
import argparse
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from custom_vision.pickup import compact_frame, CLEAR
from custom_vision.practice import tag_frame


def examples():
    packet = dict(boot_id="synthetic-practice", packet_seq=10, connected=True,
                  capture_server_us=990000, time_sync_valid=True,
                  timing=dict(capture_correction_verified=True, capture_correction_uncertainty_ms=1.25),
                  frame_size=[800,600], detections=[dict(label="fuel",bbox_xyxy=[320,200,400,260],confidence=.93)],
                  objects=dict(targets=[dict(label="fuel",valid=True,observed=True,predicted=False,
                    method="rectified_stereo_depth", translation_m=[2.1,.4,.075],track_id=77,
                    uncertainty=dict(max_position_std_m=.055),confidence=.93,track_observations=8)]))
    metric = dict(mode="metric",label="fuel",revision=123,depth=(CLEAR,[(2.3,-.7,.28)]))
    yield compact_frame(packet, metric)
    yield compact_frame(packet, dict(label="fuel",mode="pixels",revision=0))
    yield compact_frame(dict(packet,time_sync_valid=False), metric)
    pose = dict(valid=True,inlier_tag_count=2,reprojection_error_px=.85,ambiguity=.05,
                field_to_robot=dict(translation_m=[1.2,2.1,.01],rotation_quaternion_wxyz=[1,0,0,0]))
    yield tag_frame(dict(packet,localization=pose),555)
    yield tag_frame(dict(packet,connected=False),555)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--output",type=Path,required=True)
    cli.add_argument("--check",action="store_true")
    args = cli.parse_args()
    data = "".join(",".join(map(str, record))+"\n" for record in examples())
    if args.check:
        if args.output.read_text() != data:
            raise SystemExit("Practice producer and Java fixture differ")
    else:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(data)


if __name__ == "__main__":
    main()
