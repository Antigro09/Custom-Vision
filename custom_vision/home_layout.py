"""Generate a WPILib layout for upright practice tags in a measured local rectangle."""
import argparse
import json
import math
from pathlib import Path

from .localization import validate_field_layout


def make_layout(length, width, tags):
    entries = []
    for index, x, y, z, yaw_deg in tags:
        if (not math.isfinite(index) or int(index) != index or not 33 <= index <= 586
                or not 0 <= x <= length or not 0 <= y <= width
                or not math.isfinite(z) or z <= 0 or not math.isfinite(yaw_deg)):
            raise ValueError("use distinct practice IDs 33-586 and finite tag centers inside the room")
        half = math.radians(yaw_deg) / 2
        q = dict(W=math.cos(half), X=0., Y=0., Z=math.sin(half))
        entries.append(dict(ID=int(index), pose=dict(translation=dict(x=x, y=y, z=z),
                                                     rotation=dict(quaternion=q))))
    return validate_field_layout(dict(field=dict(length=length, width=width), tags=entries))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--length", type=float, required=True)
    parser.add_argument("--width", type=float, required=True)
    parser.add_argument("--tag", type=float, required=True, action="append", nargs=5,
                        metavar=("ID", "X_M", "Y_M", "Z_M", "FACE_YAW_DEG"))
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    layout = make_layout(args.length, args.width, args.tag)
    args.output.parent.mkdir(exist_ok=True, parents=True)
    with args.output.open("x") as out:
        json.dump(layout, out, indent=2, allow_nan=False)
        out.write("\n")


if __name__ == "__main__":
    main()
