"""Temporary practice observations. No actuator requests or depth clearance."""

import hashlib
import json
import secrets

from custom_vision.nt_clock import NtClockAdapter

TOPIC = "/Kitbot/Practice/MonoV1"


def binding(plane):
    data = json.dumps(
        plane.data, sort_keys=True, allow_nan=False, separators=(",", ":")
    ).encode()
    return int.from_bytes(hashlib.sha256(data).digest()[:6], "big")


def packet(plane, boot, stamp, detections, tracks):
    if not stamp:
        return []
    ids = {r["index"]: r["id"] for r in tracks if r["index"] is not None}
    row = [binding(plane), boot, stamp]
    for i, d in enumerate(detections):
        if d.get("label") != "fuel":
            if d.get("confidence", 0) >= 0.25:
                return []
            continue
        hit = plane.hit(i, d)
        if (
            hit is None
            or i not in ids
            or hit.sigma > (0.06 if hit.x <= 1.85 else 0.09)
            or d["confidence"] < 0.50
        ):
            return []
        row.extend([ids[i], hit.x, hit.y])
    return row


class Sender:
    def __init__(self, plane):
        import ntcore

        self.clock = NtClockAdapter(ntcore)
        self.nt = ntcore.NetworkTableInstance.create()
        self.nt.startClient4("1086-mono-practice")
        self.nt.setServerTeam(1086)
        self.pub = self.nt.getDoubleArrayTopic(TOPIC).publish(
            ntcore.PubSubOptions(periodic=0.01, sendAll=True, keepDuplicates=True)
        )
        self.plane = plane
        self.boot = secrets.randbelow(2**46) + 1
        print("Practice survey revision", binding(plane), flush=True)

    def send(self, us, dets, tracks):
        stamp = self.clock.capture_server_us(self.nt, us)
        row = packet(self.plane, self.boot, stamp, dets, tracks)
        self.pub.set(row)
        return "Mono observations" if row else "Mono held"

    def close(self):
        self.pub.set([])
        self.nt.flush()
        self.pub.close()
        self.nt.stopClient()
