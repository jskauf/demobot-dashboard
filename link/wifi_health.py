"""Read the active Wi-Fi link and passive interface counters once per request."""
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import time


def parse(output):
    if not output.startswith("Connected to "):
        return {"connected": False}
    fields = {k.strip(): v.strip() for k, _, v in
              (line.partition(":") for line in output.splitlines()[1:])}

    def number(name):
        match = re.match(r"-?\d+(?:\.\d+)?", fields.get(name, ""))
        return float(match[0]) if match else None

    return dict(connected=True, ssid=fields.get("SSID"), frequency=number("freq"),
                signal=number("signal"), txLink=number("tx bitrate"),
                rxLink=number("rx bitrate"))


def read():
    result = subprocess.run(("/usr/sbin/iw", "dev", "wlan0", "link"), capture_output=True,
                            timeout=.5, text=True, errors="replace", check=True)
    data = parse(result.stdout)
    if not data["connected"]:
        return data, None
    # Kernel interface counters include other applications and the VPN.
    stats = Path("/sys/class/net/wlan0/statistics")
    tx, rx = (int((stats / name).read_text()) for name in ("tx_bytes", "rx_bytes"))
    # Wireless Extensions discard.retry is the cumulative TX retry-limit count.
    failed = next((int(line.split()[8]) for line in Path("/proc/net/wireless").read_text().splitlines()
                   if line.lstrip().startswith("wlan0:") and len(line.split()) >= 9), None)
    return data, (time.monotonic(), tx, rx, failed, result.stdout.splitlines()[0])


def rates(previous, current):
    if not previous or not current or previous[-1] != current[-1]:
        return {}
    elapsed = current[0] - previous[0]
    if not .25 < elapsed < 4:
        return {}
    return {name: round((b-a)*factor/elapsed, 3)
            for name, a, b, factor in zip(("tx", "rx", "failed"), previous[1:4],
                                          current[1:4], (8e-6, 8e-6, 1))
            if a is not None and b is not None and b >= a}


if __name__ == "__main__":
    os.nice(10)
    prev = None
    for request in sys.stdin:
        if request != "read\n":
            break
        try:
            sample, current = read()
            sample.update(rates(prev, current))
            prev = current
        except (OSError, ValueError, subprocess.SubprocessError):
            prev, sample = None, {"unavailable": True}
        print(json.dumps(sample, separators=(",", ":")), flush=True)
