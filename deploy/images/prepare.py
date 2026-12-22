#!/usr/bin/env python3
"""Reconstruct SD images from the release. Only creates regular files, never flashes drives."""
import argparse
import base64
import hashlib
import lzma
import os
from pathlib import Path
import shutil
import struct
import subprocess
import tempfile
import zipfile
import zlib

PI_RELEASE = "https://github.com/Antigro09/Custom-Vision/releases/download/vision-sd-v1/"
JET_RELEASE = "https://github.com/Antigro09/Custom-Vision/releases/download/vision-sd-v2/"
JETPACK = "https://developer.nvidia.com/downloads/embedded/L4T/r36_Release_v4.4/jp62-r1-orin-nano-sd-card-image.zip"
BASE_SHA = "3cfaa8346b96aa82529cdb72faf4550cbb43ecee1efc6f1b616d52dfe199916d"
PI_SHA = "f4aa8b1ff64f000159f2339264a65deab633626a009180253aae2025acb595fc"
PATCH_SHA = "5e5a4570b6d540ca756c1cc4aace2e091c69dc6724e0892e5073a42c6e9a6bfd"
FINAL_SHA = "9e5290899b1ec6c44ceb15026998f03d3b072619e42258cd72d7076a2b49ffa7"
PI = "1086-tags-orangepi5-arm64.img"
JET = "1086-objects-orin-nano.img"
SLOT = b"# CUSTOM-VISION-PAIR-ED25519".ljust(80, b" ") + b"\n"


def sha(path):
    h = hashlib.sha256()
    with path.open("rb") as fp:
        for chunk in iter(lambda: fp.read(4 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def get(path, url, expected):
    if not path.exists():
        print("Downloading", path, flush=True)
        with tempfile.TemporaryDirectory(dir=path.parent) as work:
            temp = Path(work) / "download"
            subprocess.run(["curl", "-qfL", "--retry", "3", "--proto", "=https",
                            "--proto-redir", "=https", url, "-o", str(temp)], check=True)
            if sha(temp) != expected:
                raise ValueError("Unexpected download digest for " + path.name)
            temp.rename(path)
    elif not path.is_file() or sha(path) != expected:
        raise ValueError(f"Checksum mismatch. Move {path} aside and retry.")
    return path


def public_key(path):
    if not path:
        identity = Path.home()/".ssh"/"1086_orangepi5"
        identity.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        path = identity.with_suffix(".pub")
        if not identity.exists() and not path.exists():
            subprocess.run(["ssh-keygen", "-q", "-t", "ed25519", "-N", "",
                            "-f", str(identity)], check=True)
        if not identity.is_file():
            raise ValueError("Missing matching private key")
    parts = path.read_bytes().strip().split(maxsplit=2)
    if len(parts) < 2 or parts[0] != b"ssh-ed25519":
        raise ValueError("Provide one OpenSSH Ed25519 .pub file")
    raw = base64.b64decode(parts[1], validate=True)
    if len(raw) != 51 or not raw.startswith(b"\0\0\0\x0bssh-ed25519\0\0\0 "):
        raise ValueError("Invalid public key format")
    return b" ".join(parts[:2])+b"\n"


def pair(source, out, key):
    if len(key) != len(SLOT):
        raise ValueError("Unexpected public key size")
    with lzma.open(source) as src:
        shutil.copyfileobj(src, out, 4 << 20)
    out.seek(61816832)
    if out.read(len(SLOT)) != SLOT:
        raise ValueError("Missing pairing slot")
    out.seek(61816832)
    out.write(key)


def jetson(archive, patch, out):
    with zipfile.ZipFile(archive) as base, base.open("sd-blob.img") as src:
        shutil.copyfileobj(src, out, 4 << 20)
    if out.tell() != 24086839296:
        raise ValueError("Unexpected JetPack size")
    with patch.open("rb") as fp:
        if fp.read(8) != b"CV1086D1":
            raise ValueError("Unsupported image delta")
        decoder = zlib.decompressobj()
        pending = b""
        last = -1
        for data in iter(lambda: fp.read(65536), b""):
            pending += decoder.decompress(data)
            stop = len(pending) // 4104 * 4104
            for pos in range(0, stop, 4104):
                offset, = struct.unpack_from("<Q", pending, pos)
                if offset % 4096 or offset <= last or not 1493 << 20 <= offset < 22961 << 20:
                    raise ValueError("Invalid APP block")
                out.seek(offset)
                out.write(pending[pos+8:pos+4104])
                last = offset
            pending = pending[stop:]
        if pending or not decoder.eof or decoder.unused_data:
            raise ValueError("Invalid or truncated image delta")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("board", choices=["orangepi5", "jetson"])
    parser.add_argument("--public-key", type=Path, help="Your Orange Pi SSH .pub file")
    parser.add_argument("--base", type=Path, help="Previously downloaded NVIDIA SD ZIP")
    args = parser.parse_args()
    os.umask(0o077)
    pi = args.board == "orangepi5"
    target = Path(PI if pi else JET)
    if target.exists() or target.is_symlink():
        parser.error(f"Move {target} aside before preparing another image")
    if pi:
        key = public_key(args.public_key)
        image = get(Path(PI+".xz"), PI_RELEASE+PI+".xz", PI_SHA)
    else:
        patch = get(Path(JET+".delta"), JET_RELEASE+JET+".delta", PATCH_SHA)
        base = get(args.base or Path(JETPACK.split("/")[-1]), JETPACK, BASE_SHA)
    print("Preparing", target, flush=True)
    with tempfile.TemporaryDirectory(dir=".") as work:
        temp = Path(work)/target
        with temp.open("w+b") as out:
            if pi:
                pair(image, out, key)
            else:
                jetson(base, patch, out)
        digest = sha(temp)
        if not pi and digest != FINAL_SHA:
            raise ValueError("Final Jetson disk hash mismatch")
        temp.rename(target)
    print(digest, target)
    print("Flash this .img to a spare card. Writing a card erases its contents.")


if __name__ == "__main__":
    main()
