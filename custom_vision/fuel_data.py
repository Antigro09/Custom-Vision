"""Record synchronized FUEL examples and build a strictly grouped YOLO dataset."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import shutil
import time

import cv2
import yaml

from .config import load_config
from .stereo import Rectifier, split_pair


def labels(text):
    """Blank means the human reviewed a negative. Callers must open a real label file."""
    boxes = []
    for line in text.splitlines():
        if not line.strip():
            continue
        parts = line.split()
        if len(parts) != 5 or parts[0] != "0":
            raise ValueError("Expected class 0 and one normalized YOLO box")
        x, y, w, h = map(float, parts[1:])
        for c, size in ((x, w), (y, h)):
            if not 0 < size <= 1 or not size/2 - 1e-6 <= c <= 1 - size/2 + 1e-6:
                raise ValueError("Box outside source image")
        box = x, y, w, h
        if box in boxes:
            raise ValueError("Duplicate label")
        boxes.append(box)
    return boxes


def digest(content):
    return hashlib.sha256(content).hexdigest()


def identifier(value):
    if not isinstance(value, str) or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,79}", value):
        raise ValueError("Choose an alphanumeric name with optional dashes or underscores")
    return value


def capture(args):
    from .app import open_camera
    cfg = load_config(args.config)
    active = [p for p in cfg["pipelines"] if p.get("enabled", True)]
    if (cfg.get("device_role") != "jetson_objects" or len(active) != 1
            or active[0].get("pickup", {}).get("label") != "fuel"):
        raise ValueError("Use one active Jetson stereo FUEL pipeline")
    p = active[0]
    if not 1 <= args.count <= 10000 or not .1 <= args.interval <= 60:
        raise ValueError("Expected 1–10000 pairs, 0.1–60 seconds apart")
    for value in (args.group, args.scenario, args.session):
        identifier(value)
    out = args.root / args.session
    camera = p["camera"]
    calibration = p.get("calibration_data")
    rectify = Rectifier(calibration, camera) if calibration else None
    dirs = ["left", "right", "labels"]
    if rectify and rectify.maps:
        dirs += ["raw-left", "raw-right"]
    out.mkdir(parents=True, exist_ok=False)
    for sub in dirs:
        (out/sub).mkdir()
    metadata = dict(version=1, session=args.session, group=args.group, split=args.split,
                    scenario=args.scenario, camera=camera, calibration=calibration,
                    robot_to_camera=p.get("robot_to_camera"), rectified=bool(rectify),
                    expected=args.count, started_unix_ns=time.time_ns())
    (out/"session.json").write_text(json.dumps(metadata, indent=2, allow_nan=False)+"\n")
    handle = open_camera(camera)
    previous = 0.
    try:
        with (out/"frames.jsonl").open("x") as index:
            for number in range(args.count):
                time.sleep(args.interval)
                ok, frame = handle.read()
                if not ok:
                    raise RuntimeError("Camera failed to produce a synchronized pair")
                raw = split_pair(frame, handle.last_capture_monotonic, camera)
                if raw.captured_s <= previous:
                    raise ValueError("Repeated or out-of-order capture time")
                previous = raw.captured_s
                pair = rectify(raw) if rectify else raw
                images = dict(left=pair.left, right=pair.right)
                if pair is not raw:
                    images.update({"raw-left": raw.left, "raw-right": raw.right})
                hashes = {}
                for name, image in images.items():
                    path = out/name/f"{number:06d}.jpg"
                    ok, data = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 97])
                    if not ok:
                        raise OSError(f"Encoding failed for {path}")
                    path.write_bytes(data)
                    hashes[name] = digest(data)
                row = dict(frame=number, read_monotonic_ns=round(raw.captured_s*1e9),
                           device_skew_ms=getattr(handle, "last_skew_ms", None), sha256=hashes)
                index.write(json.dumps(row, allow_nan=False)+"\n")
                index.flush()
                print(f"{args.session} saved {number+1}/{args.count}", flush=True)
    finally:
        if handle.release() is False:
            raise RuntimeError("Could not stop the camera")
    print(f"Label {out/'left'} in {out/'labels'} with class 0 for fuel. Review every empty file.")


def audit(root):
    groups, seen, rows = {}, set(), []
    for manifest in sorted(root.glob("*/session.json")):
        folder = manifest.parent
        info = json.loads(manifest.read_text())
        part, group = info["split"], identifier(info["group"])
        if (info["version"] != 1 or identifier(info["session"]) != folder.name
                or part not in ("train", "val", "test") or groups.setdefault(group, part) != part):
            raise ValueError(f"Invalid session or group crosses splits in {manifest}")
        frames = (folder/"frames.jsonl").read_text().splitlines()
        if not frames or len(frames) != info["expected"]:
            raise ValueError(f"Incomplete session {folder}")
        expected = {"left", "right"}
        if info["rectified"] and not info["camera"]["stereo"]["format"].startswith("rectified_"):
            expected.update(("raw-left", "raw-right"))
        previous = 0
        for i, record in enumerate(frames):
            frame = json.loads(record)
            if (frame["frame"] != i or frame["read_monotonic_ns"] <= previous
                    or set(frame["sha256"]) != expected):
                raise ValueError(f"Invalid pair index in {folder}")
            previous = frame["read_monotonic_ns"]
            stereo = info["camera"]["stereo"]
            if "dual_v4l2" in stereo["format"] and not 0 <= frame["device_skew_ms"] <= stereo["max_skew_ms"]:
                raise ValueError("Invalid dual capture skew")
            stem = f"{i:06d}"
            for eye, checksum in frame["sha256"].items():
                if digest((folder/eye/(stem+".jpg")).read_bytes()) != checksum:
                    raise ValueError(f"Corrupt {eye} in {folder}/{stem}")
            ids = {frame["sha256"].get(k) for k in ("left", "raw-left")} - {None}
            if seen & ids:
                raise ValueError(f"Duplicate image in {folder}/{stem}")
            seen.update(ids)
            txt = folder/"labels"/(stem+".txt")
            if not txt.is_file():
                raise ValueError(f"Missing review for {txt}. Only use empty files for confirmed negatives")
            boxes = labels(txt.read_text())
            rows.append(dict(id=folder.name+"-"+stem, session=folder.name, stem=stem, group=group, split=part,
                             scenario=info["scenario"], boxes=len(boxes), rectified=info["rectified"],
                             left_sha256=frame["sha256"]["left"], label_sha256=digest(txt.read_bytes())))
    for split in ("train", "val"):
        if not any(row["boxes"] for row in rows if row["split"] == split):
            raise ValueError(f"Need at least one positive, independently grouped {split} set")
    return rows


def prepare(args):
    rows = audit(args.root)
    out = args.output
    out.mkdir(parents=True, exist_ok=False)
    dataset = {"path": str(out.resolve()), "names": {0: "fuel"}}
    for split in ("train", "val", "test"):
        subset = [r for r in rows if r["split"] == split]
        if not subset:
            continue
        for sub in ("images", "labels"):
            (out/sub/split).mkdir(parents=True)
        files = []
        for r in subset:
            for src, dst, ext in (("left","images",".jpg"), ("labels","labels",".txt")):
                shutil.copyfile(args.root/r["session"]/src/(r["stem"]+ext), out/dst/split/(r["id"]+ext))
            files.append("./images/"+split+"/"+r["id"]+".jpg\n")
        dataset[split] = split+".txt"
        (out/dataset[split]).write_text("".join(files))
        print(split, len(files), "images,", sum(r["boxes"] for r in subset), "boxes")
    (out/"audit.json").write_text(json.dumps(rows, indent=2)+"\n")
    (out/"fuel.yaml").write_text(yaml.safe_dump(dataset))


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    commands = cli.add_subparsers(dest="command", required=True)
    record = commands.add_parser("capture")
    record.add_argument("--config", type=Path, required=True)
    record.add_argument("--session", required=True, help="Unique run name")
    record.add_argument("--group", required=True, help="Common day/site for all related runs")
    record.add_argument("--scenario", required=True, help="spread, cluster, crossing, empty, tape, ...")
    record.add_argument("--split", choices=["train","val","test"], required=True)
    record.add_argument("--count", type=int, default=30)
    record.add_argument("--interval", type=float, default=.5)
    build = commands.add_parser("prepare")
    build.add_argument("--output", type=Path, required=True, help="New dataset directory")
    for parser in (record, build):
        parser.add_argument("--root", type=Path, default=Path("data/sessions"))
    args = cli.parse_args()
    (capture if args.command == "capture" else prepare)(args)


if __name__ == "__main__":
    main()
