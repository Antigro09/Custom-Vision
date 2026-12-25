"""Build an opt-in, source-only overlay for the private V8 installation."""

import argparse
import tarfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MODULES = (
    "__init__.py",
    "__main__.py",
    "geometry.py",
    "mono.py",
    "contact.py",
    "demo.py",
    "session.py",
    "telemetry.py",
    "teleop.py",
    "score.py",
    "inspector.html",
)


def build(path, world):
    sources = {
        f"custom_vision/driveway/{n}": ROOT / "custom_vision" / "driveway" / n
        for n in MODULES
    }
    for name in ("__init__.py", "fuel_motion.py"):
        sources["frc_world_model/" + name] = world / "frc_world_model" / name
    for name in [
        "config/v8-brio-bench.yaml",
        "docs/DRIVEWAY.md",
        "deploy/jetson/driveway.sh",
        "deploy/jetson/practice-camera",
        "deploy/jetson/practice-camera.service",
        "deploy/jetson/driveway.py",
    ]:
        sources[name] = ROOT / name
    if any(p.is_symlink() or not p.is_file() for p in sources.values()):
        raise ValueError("Check both source trees before packaging")
    with tarfile.open(path, "x:gz", format=tarfile.USTAR_FORMAT) as bundle:
        for name, p in sources.items():
            info = bundle.gettarinfo(str(p), arcname="1086-inspector/" + name)
            info.uid = info.gid = 0
            info.uname = info.gname = ""
            with p.open("rb") as f:
                bundle.addfile(info, f)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--world", type=Path, default=ROOT.parent / "FRC-World-Model")
    args = parser.parse_args()
    build(args.out, args.world)
