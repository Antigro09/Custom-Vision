"""Entry point from an extracted bundle alongside the installed vision runtime."""

import runpy
import sys
from pathlib import Path

import custom_vision

if __name__ == "__main__":
    root = Path(__file__).resolve().parents[2]
    sys.path.insert(0, str(root))
    custom_vision.__path__.insert(0, str(root / "custom_vision"))
    runpy.run_module("custom_vision.driveway", run_name="__main__")
