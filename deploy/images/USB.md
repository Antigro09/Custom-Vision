# Team 1086 USB recovery

These are boot disks for a cold restart. Each USB drive runs its own copy of Custom Vision. It leaves the SD card alone. Keep the two original microSD cards and label each stick with its board and role.

| USB image | Suggested drive | Initial setup |
| --- | --- | --- |
| `1086-tags-orangepi5-usb.img` | 16 GB or larger | Plain Orange Pi 5, AprilTags. Uses the prepared SD image's SSH public key. |
| `1086-objects-orin-nano-usb.img` | 64 GB or larger | Jetson Orin Nano developer kit, FUEL. Use compatible JetPack 6 firmware. Complete NVIDIA setup and the TensorRT engine build before competition. |
| `1086-objects-orin-nano-v8-shadow-usb.img` | 64 GB or larger | Private Jetson test setup with the shared detector and read-only motion model. Complete the same first boot and check both services. |

**Status** — File checks only. Physical USB boot, boot order and the robot network still need testing. All variants start the vision service at boot and seek team 1086 NT4. Live calibration is kept separate. Keep paired images private.

## At the bench

1. Verify the matching SHA-256 sidecars. On a Mac in this folder run `shasum -a 256 -c *.img.sha256`. Write each raw image with verification enabled to a separate spare USB mass storage drive. Writing erases the selected drive. Disconnect other writable media first. Decline any macOS prompt to initialize Linux partitions.
2. Keep the drivetrain disabled. With the board powered off, attach its stick directly. Boot from SD first and inspect firmware as described below. A USB stick alone cannot set the board's boot order.
3. After confirming the board has its own working boot firmware, shut down, disconnect power and remove the SD. Cold boot from USB alone. Run `findmnt -no SOURCE /`, `lsblk -o NAME,TRAN,SIZE,MODEL,MOUNTPOINT` and `cat /etc/1086-recovery`. Match the mounted root to the USB disk and verify the board marker. Check again after first-boot setup and expansion.
4. On Jetson, use a monitor or USB serial console for NVIDIA's initial account setup. Expand APP if offered. Let `sudo journalctl -fu custom-vision` finish reporting the engine build. Select console boot after setup with `sudo systemctl set-default multi-user.target` if desired. On Pi, verify the new SSH host fingerprint locally. Use a separate SSH HostKeyAlias for recovery if the same hostname has a different host key. Keep host key checks enabled.
5. Restore the matching camera settings and measured calibration for each device. Verify `systemctl is-active custom-vision`, dashboard frames, correct camera role, valid tag pose or FUEL results, increasing frame IDs, time sync and data age on the roboRIO. Use Ethernet. Do not publish a duplicate station for the same role.
6. Test the sequence twice with power disconnected between changes. Both devices present should start SD. USB alone should start recovery. Reinsert SD and confirm SD wins again. Record startup time, root device and NT4 readiness each time. Keep USB connected at power-on for automatic fallback.

## Board setup for SD first, USB second

**Orange Pi 5.** A missing SD needs a compatible loader in onboard SPI flash. The v1 Armbian package's standard SPI binary contains a boot scan with `mmc1 mmc0 nvme scsi usb pxe dhcp spi`. Leave other boot disks disconnected. Saved U-Boot settings can override those defaults. Run `sudo python3 fallback.py` on the Pi to examine the existing SPI defaults read-only. An empty or incompatible SPI needs a separate board-specific installation with a recovery plan. Verify the exact board revision and back up the current SPI contents before using [Armbian's bootloader installer](https://docs.armbian.com/getting-started/install-to-internal-storage/). The USB builder never flashes SPI.

**Jetson.** Use [NVIDIA UEFI](https://docs.nvidia.com/jetson/archives/r36.4.4/DeveloperGuide/SD/Bootloader/UEFI.html) with the SD and [USB drive](https://docs.nvidia.com/jetson/archives/r36.4.4/DeveloperGuide/SD/FlashingSupport.html#flashing-to-a-usb-drive) present at power-on. Press Esc. Under Boot Maintenance Manager, select Boot Options, Change Boot Order, put SD first and the recovery USB second, then save. A one-time Boot Manager selection is useful for testing. For Linux setup, run `sudo python3 fallback.py` on the Jetson. Identify the actual entries and run `sudo python3 fallback.py --order SD_ID USB_ID` with their four-digit hexadecimal IDs. It prints proposed [efibootmgr](https://manpages.ubuntu.com/manpages/jammy/man8/efibootmgr.8.html) and rollback commands. Confirm both device labels before applying and save the rollback command. The helper makes no changes.

**Failure limits.** Firmware can try another device only while it still controls startup. A partially readable card may hang after loading the kernel. A read-only filesystem or a failed vision process may also boot normally. For those cases, shut down safely, remove power and the SD, and restart on the tested USB. If SPI or UEFI is damaged, use a known-good spare SD or the board's firmware recovery procedure.

## Rebuild from the prepared SD files

Use [the SD preparation guide](https://github.com/Antigro09/Custom-Vision/tree/main/deploy/images) first. On Linux use Python 3.11+, e2fsprogs, fdisk, gdisk and util-linux. Use an empty output directory on a filesystem that supports large files. Allow 55 GB of extra space for the Jetson build. Run from that directory with the scripts together.

```sh
python3 /path/to/deploy/images/usb.py orangepi5 /path/to/1086-tags-orangepi5-arm64.img
python3 /path/to/deploy/images/usb.py jetson /path/to/1086-objects-orin-nano.img
```

The builder checks the Orange Pi v1 or Jetson v1/v2 input hash, normalizing only the Pi key slot. It creates fresh GPT identifiers and an ext4 UUID, updates the Pi boot environment and fstab or the Jetson extlinux APP target, then checks the filesystem, partition geometry, boot payload, service and NT4 settings. The generated SHA-256 values are unique per build. Run in the existing Orange Pi builder container on macOS with the scripts mounted read-only and a separate work directory, no device mounts or privileged mode.


### Private Kitbot USB

For the separate V8 + motion variant, use the SHA-256 recorded by [your trusted private build](../jetson/sd/README.md#private-kitbot-card). Each build has its own hash. The public image pins stay in effect for the standard commands above. Supply the private digest only for your own checked build.

```sh
python3 /path/to/deploy/images/usb.py jetson /path/to/1086-objects-orin-nano-v8-shadow.img --kitbot-sha256 YOUR_PRIVATE_BUILD_SHA256
```

The builder verifies that exact digest, the shared V8 model path, Java output, the two boot services and paired camera launcher. It gives the USB disk its own partition and filesystem IDs and a `profile=v8-shadow` marker in `/etc/1086-recovery`. After an actual USB start verify the root is on USB, check `systemctl is-active custom-vision world-model` and open both dashboards. Do the first-boot setup and engine build before relying on it. Firmware boot order still has to be tested with both pieces of media present. The USB image does not change board firmware.
