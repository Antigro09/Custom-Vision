#!/usr/bin/env python3
"""Read-only boot inspection. Print a Jetson boot-order command only for explicit active entries."""
import argparse
from pathlib import Path
import re
import subprocess


def plan(report, sd, usb):
    order = re.findall(r"^BootOrder: ([0-9a-fA-F,]+)$", report, re.M)
    if len(order) != 1 or re.search(r"^BootNext:", report, re.M):
        raise ValueError("Missing BootOrder or a one-time boot is pending")
    old = order[0].upper().split(",")
    active = {k.upper(): v for k, v in re.findall(r"^Boot([0-9a-fA-F]{4})\*\s+(.+)$", report, re.M)}
    sd, usb = sd.upper(), usb.upper()
    if (len(set(old)) != len(old) or not all(re.fullmatch("[0-9A-F]{4}", i) for i in old)
            or sd == usb or not all(i in active and i in old for i in (sd, usb))):
        raise ValueError("Choose two distinct active IDs already in BootOrder")
    if not re.search(r"\b(SD|SDCARD|SDMMC)\b", active[sd], re.I) or not re.search(
            r"\bUSB\b", active[usb], re.I):
        raise ValueError("Unclear boot labels. Check the UEFI menu manually.")
    return ",".join([sd, usb] + [i for i in old if i not in (sd, usb)]), ",".join(old)


def inspect_spi(data):
    targets = re.search(rb"boot_targets=([a-z0-9 ]+)\x00", data)
    if not targets or b"bootcmd=bootflow scan -lb\0" not in data:
        raise ValueError("Cannot confirm the SPI bootloader. Check the board before removing SD.")
    devices = targets[1].decode().split()
    if not all(d in devices for d in ("mmc0", "mmc1", "usb")) or any(
            devices.index(d) > devices.index("usb") for d in ("mmc0", "mmc1")):
        raise ValueError("Cannot confirm SD before USB in compiled defaults")
    return " ".join(devices)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--order", nargs=2, metavar=("SD_ID", "USB_ID"))
    args = parser.parse_args()
    model = Path("/proc/device-tree/model").read_text().strip("\0\n")
    print(model)
    subprocess.run(["findmnt", "-no", "SOURCE", "/"], check=True)
    subprocess.run(["lsblk", "-o", "NAME,SIZE,TRAN,MODEL,PARTUUID,MOUNTPOINT"], check=True)
    marker = Path("/etc/1086-recovery")
    print(marker.read_text() if marker.exists() else "No 1086 USB marker on current root")
    if "Jetson Orin Nano" in model:
        report = subprocess.check_output(["efibootmgr"], text=True)
        print(report)
        if args.order:
            new, old = plan(report, *args.order)
            if old == new:
                print("Selected entries already first and second")
            else:
                print("Review device IDs before applying. No change was made.")
                print("Apply    sudo efibootmgr -o", new)
                print("Restore  sudo efibootmgr -o", old)
    elif model.strip().lower() == "orange pi 5" and not args.order:
        with open("/dev/mtd0", "rb") as spi:
            print("SPI compiled defaults only:", inspect_spi(spi.read(16 << 20)))
        print("Saved U-Boot settings may override these. Verify with cold boots.")
    else:
        parser.error("Unsupported model or options. Check board firmware manually.")


if __name__ == "__main__":
    main()
