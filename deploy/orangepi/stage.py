"""Copy only public source to the isolated ARM build directory."""
from pathlib import Path
import shutil
import sys

ROOT = Path(__file__).resolve().parents[2]


def stage(out):
    out.mkdir(exist_ok=True, parents=True)
    files = ["config/orange-pi-four.yaml", "CMakeLists.txt", "pyproject.toml", "config/orange-pi-tags.yaml",
             "config/vision.yaml", "config/objects.yaml", "config/jetson-track.yaml",
             # Shared camera-control tests use the Brio fixture. runtime.sh only installs Pi profiles.
             "config/jetson-brio.yaml", "config/jetson-stereo.yaml", "deploy/orangepi/compile.sh"]
    for pattern in ("custom_vision/*.py", "custom_vision/static/*.html",
                    "custom_vision/static/*.js", "custom_vision/static/*.css",
                    "native/*.cpp", "native/*.hpp", "native/*.h", "native/*.cu", "native/*.c",
                    "tests/*.py", "scripts/*.py", "protocol/*.json", "protocol/fixtures/*.json",
                    "protocol/fixtures/*.jsonl"):
        files.extend(str(p.relative_to(ROOT)) for p in ROOT.glob(pattern))
    for file in files:
        path = ROOT/file
        if path.is_symlink() or not path.resolve().is_relative_to(ROOT):
            raise ValueError("refusing linked source")
        (out/file).parent.mkdir(parents=True,exist_ok=True)
        shutil.copy2(path, out/file)


if __name__ == "__main__":
    stage(Path(sys.argv[1]))
