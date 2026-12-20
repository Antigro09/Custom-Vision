"""Apply the offline editor's reviewed frames to one matching FUEL session."""
import argparse
import json
from pathlib import Path
import tempfile

from custom_vision.fuel_data import digest, identifier, labels


def apply(review, root, replace=False, dry_run=False):
    if review.get("version") != "1086-fuel-review-v1" or not review.get("changes"):
        raise ValueError("Expected a nonempty FUEL review")
    session = identifier(review["session"])
    folder = root / session
    target = folder / "labels"
    if folder.is_symlink() or target.is_symlink() or not target.is_dir():
        raise ValueError("Expected the original session and its labels directory")
    info = json.loads((folder / "session.json").read_text())
    index = (folder / "frames.jsonl").read_bytes()
    frames = [json.loads(line) for line in index.splitlines()]
    if (info["version"] != 1 or info["session"] != session or len(frames) != info["expected"]
            or digest(index) != review.get("index_sha256")):
        raise ValueError("Session does not match this review")
    seen, plan = set(), []
    for row in review["changes"]:
        i = row["frame"]
        if type(i) is not int or not 0 <= i < len(frames) or i in seen or frames[i]["frame"] != i:
            raise ValueError("Invalid or repeated frame")
        seen.add(i)
        image = folder / "left" / f"{i:06}.jpg"
        expected = frames[i]["sha256"]["left"]
        if row["image_sha256"] != expected or digest(image.read_bytes()) != expected:
            raise ValueError(f"Source image changed at frame {i}")
        text = row["text"]
        if not isinstance(text, str) or len(text) > 100000:
            raise ValueError("Invalid review text")
        count = len(labels(text))
        if row["confirmed_empty"] is not (count == 0):
            raise ValueError(f"Review empty status at frame {i}")
        dest = target / f"{i:06}.txt"
        if dest.is_symlink():
            raise ValueError(f"Invalid destination {dest}")
        new = text.encode()
        old = dest.read_bytes() if dest.exists() else None
        if old == new:
            continue
        if row["before_sha256"] != (digest(old) if old is not None else None):
            raise ValueError(f"Labels changed since opening {dest}. Reopen the session")
        if old is not None and not replace:
            raise ValueError("Existing labels would change. Review first, then use --replace to back up and edit")
        plan.append((dest, old, new))
    if dry_run or not plan:
        return len(plan), None
    # Validate the entire patch before writing any labels. Preserve replaced files.
    backup = None
    if any(old is not None for _, old, _ in plan):
        backup = Path(tempfile.mkdtemp(prefix="labels-before-", dir=folder))
        for dest, old, _ in plan:
            if old is not None:
                (backup / dest.name).write_bytes(old)
    with tempfile.TemporaryDirectory(dir=folder) as work:
        for dest, old, new in plan:
            temp = Path(work) / dest.name
            temp.write_bytes(new)
            if old is None:
                dest.hardlink_to(temp)
            else:
                if dest.is_symlink() or dest.read_bytes() != old:
                    raise ValueError(f"Labels changed during import at {dest}")
                temp.replace(dest)
    return len(plan), backup


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("review", type=Path)
    parser.add_argument("--root", type=Path, default=Path("data/sessions"))
    parser.add_argument("--replace", action="store_true", help="Back up and edit previously reviewed files")
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()
    try:
        review = json.loads(args.review.read_text())
        count, backup = apply(review, args.root, args.replace, args.dry_run)
    except (ValueError, OSError, KeyError, TypeError) as exc:
        parser.error(str(exc))
    print(f"{review['session']}  {count} label files {'pending' if args.dry_run else 'written'}")
    if backup:
        print(f"Previous labels in {backup}")


if __name__ == "__main__":
    main()
