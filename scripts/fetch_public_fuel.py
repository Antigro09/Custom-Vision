#!/usr/bin/env python3
"""Fetch pinned, public REBUILT examples and official YOLO26n weights. No Hub login."""
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
from pathlib import Path
import re
import subprocess
from tempfile import NamedTemporaryFile

ROOT = Path(__file__).resolve().parents[1]
PUBLIC = ROOT / "data" / "project516"
DATA_REV = "4040182cc1e330c40d217d6ac7581bc6b2daabda"
MODEL_REV = "070ac3c51435984d992ba92eb3f234daf4e4500d"
WEIGHTS = "9b09cc8bf347f0fc8a5f7657480587f25db09b34bf33b0652110fb03a8ad4fef"
HOST = "https://huggingface.co"
DATA = "datasets/project516/rebuilt-fuel-dataset"


def curl(url, *args):
    return subprocess.run(["curl", "-q", "-fsSL", "--proto", "=https", "--proto-redir",
                           "=https", "--max-time", "180", "--retry", "4",
                           "--retry-all-errors", *args, url], check=True,
                          stdout=subprocess.PIPE).stdout


def matches(path, entry):
    if not path.is_file() or path.stat().st_size != entry["size"]:
        return False
    if "lfs" in entry:
        return hashlib.sha256(path.read_bytes()).hexdigest() == entry["lfs"]["oid"]
    header = f"blob {entry['size']}".encode() + bytes([0])
    return hashlib.sha1(header + path.read_bytes()).hexdigest() == entry["oid"]


def download(url, out, entry):
    if matches(out, entry):
        return
    out.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile(dir=out.parent, delete=False) as fp:
        temp = Path(fp.name)
    try:
        curl(url, "--output", str(temp), "--max-filesize", str(max(1_048_576, entry["size"] + 1)))
        if not matches(temp, entry):
            raise ValueError(f"Size or digest mismatch for {out.name}")
        temp.replace(out)
        print("Verified", out.name, flush=True)
    finally:
        temp.unlink(missing_ok=True)


def fetch_record(entry):
    name = entry["path"]
    if not re.fullmatch(r"[1-9][0-9]?\.(png|txt)|README\.md", name):
        return
    if not 0 <= entry["size"] <= 50_000_000:
        raise ValueError(name)
    download(f"{HOST}/{DATA}/resolve/{DATA_REV}/{name}?download=true", PUBLIC / name, entry)


def main():
    tree = json.loads(curl(f"{HOST}/api/{DATA}/tree/{DATA_REV}"))
    download(f"{HOST}/Ultralytics/YOLO26/resolve/{MODEL_REV}/yolo26n.pt?download=true",
             ROOT / "models" / "yolo26n.pt", {"size": 5544453, "lfs": {"oid": WEIGHTS}})
    with ThreadPoolExecutor(max_workers=4) as pool:
        list(pool.map(fetch_record, tree))
    (PUBLIC / "source.json").write_text(json.dumps({
        "url": f"{HOST}/{DATA}", "commit": DATA_REV, "license": "AGPL-3.0",
        "model": f"{HOST}/Ultralytics/YOLO26", "model_commit": MODEL_REV,
        "model_sha256": WEIGHTS, "entries": tree}, indent=2) + "\n")
    print("Verified public sample. 3.txt is missing a corresponding image.")


if __name__ == "__main__":
    main()
