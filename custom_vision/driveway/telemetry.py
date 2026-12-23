"""DriveV1 subscription only. Retain all received rows and refuse pose extrapolation."""

import itertools
import math
from bisect import bisect_left

from custom_vision.nt_clock import NtClockAdapter

TOPIC = "/WorldModel/DriveV1"


def valid(r):
    return (
        len(r) == 17
        and all(type(x) in (int, float) and math.isfinite(x) for x in r)
        and all(0 <= x < 2**53 and int(x) == x for x in r[:7])
        and r[5:7] == [1, 0]
        and 0 <= r[1] - r[2] <= 10000
        and r[2] > 0
        and 0 < r[16] <= 1
        and max(map(abs, r[7:16])) < 1e5
    )


class Link:
    """Separate client from either competition service. No NT publishers."""

    def __init__(self, team=None, instance=None):
        self.nt = None
        self.epoch = 0
        self.connected = False
        self.owned = False
        self.last = None
        if team is None and instance is None:
            return
        import ntcore

        self.clock = NtClockAdapter(ntcore)
        self.owned = instance is None
        self.nt = (
            instance if instance is not None else ntcore.NetworkTableInstance.create()
        )
        if self.owned:
            self.nt.startClient4("1086-camera-recorder")
            self.nt.setServerTeam(team)
        self.sub = self.nt.getDoubleArrayTopic(TOPIC).subscribe(
            [],
            ntcore.PubSubOptions(
                periodic=0.005, sendAll=True, keepDuplicates=True, pollStorage=256
            ),
        )

    def read(self, captured_us):
        rows = []
        if self.nt is None:
            return {"server_us": None, "epoch": 0, "link": "off", "rows": []}
        connected = self.nt.isConnected()
        if connected != self.connected:
            self.epoch += 1
            self.connected = connected
            self.last = None
        for event in self.sub.readQueue():
            row = list(event.value)
            if not valid(row):
                self.epoch += 1
                self.last = None
                continue
            if self.last and not continuous(self.last, row):
                self.epoch += 1
            self.last = row
            rows.append({"epoch": self.epoch, "row": row})
        stamp = self.clock.capture_server_us(self.nt, captured_us)
        return {
            "server_us": stamp,
            "epoch": self.epoch,
            "link": "synced" if stamp else "waiting",
            "rows": rows,
        }

    def close(self):
        if self.nt is not None:
            self.sub.close()
            if self.owned:
                import ntcore

                self.nt.stopClient()
                ntcore.NetworkTableInstance.destroy(self.nt)
            self.nt = None


def continuous(a, b):
    return (
        b[0] == a[0] + 1
        and b[3:7] == a[3:7]
        and 0 < b[2] - a[2] <= 40000
        and 0 < b[1] - a[1] <= 40000
    )


class PoseIndex:
    """Second pass after capture. Match only two consecutive samples within one epoch."""

    def __init__(self, records):
        self.groups = {}
        for record in records:
            for e in record["telemetry"]["rows"]:
                r = e["row"]
                if valid(r):
                    self.groups.setdefault(e["epoch"], []).append(r)
        self.times = {k: [r[2] for r in rows] for k, rows in self.groups.items()}
        for k, times in self.times.items():
            if any(b <= a for a, b in itertools.pairwise(times)):
                self.groups[k] = []

    def lookup(self, entry, offset_ms):
        epoch = entry["epoch"]
        rows = self.groups.get(epoch)
        if (
            not rows
            or entry["link"] != "synced"
            or entry["server_us"] is None
            or offset_ms is None
        ):
            return None
        if not math.isfinite(offset_ms) or not 0 <= offset_ms <= 200:
            raise ValueError("Invalid measured read delay")
        t = entry["server_us"] - round(offset_ms * 1000)
        i = bisect_left(self.times[epoch], t)
        if i == 0 or i >= len(rows):
            return None
        a, b = rows[i - 1 : i + 1]
        if not continuous(a, b):
            return None
        w = (t - a[2]) / (b[2] - a[2])
        return (
            a[7] + w * (b[7] - a[7]),
            a[8] + w * (b[8] - a[8]),
            a[9] + w * math.remainder(b[9] - a[9], 2 * math.pi),
        )
