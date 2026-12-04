import math
import os
import re
import select
import subprocess
import time

SDK = "/home/demobot/rplidar_sdk/output/Linux/Release/ultra_simple"
PORT = "/dev/ttyUSB0"
BAUD = "460800"

command = [
    "sudo", "-n", "stdbuf", "-oL", SDK,
    "--channel", "--serial", PORT, BAUD
]
process = subprocess.Popen(
    command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT
)

import matplotlib.pyplot as plt

fig, ax = plt.subplots(subplot_kw={"projection": "polar"})
ax.set_theta_zero_location("N")
ax.set_theta_direction(-1)
ax.set_ylim(0, 12)
ax.set_title("RPLIDAR C1 live scan — close this window to stop")
points = {}
plot, = ax.plot([], [], ".", markersize=2)

pattern = re.compile(rb"theta:\s*([\d.]+)\s+Dist:\s*([\d.]+)\s+Q:\s*(\d+)")
buffer = b""
last_angle = None
last_draw = 0

print("Lidar scan running. Close the plot window to stop.")

try:
    while plt.fignum_exists(fig.number):
        ready, _, _ = select.select([process.stdout], [], [], 0.05)

        if ready:
            chunk = os.read(process.stdout.fileno(), 4096)
            if not chunk:
                break

            buffer += chunk
            lines = buffer.split(b"\n")
            buffer = lines.pop()

            for line in lines:
                match = pattern.search(line)
                if not match:
                    print(line.decode(errors="replace"))
                    continue

                angle = float(match.group(1))
                distance_mm = float(match.group(2))
                quality = int(match.group(3))

                # Start a fresh set of points when the scan passes 360°.
                if last_angle is not None and angle < last_angle - 180:
                    points.clear()
                last_angle = angle

                if distance_mm > 0 and quality > 0:
                    points[round(angle, 1)] = distance_mm / 1000

        if time.time() - last_draw >= 0.1:
            angles = [math.radians(a) for a in points]
            distances = list(points.values())
            plot.set_data(angles, distances)
            fig.canvas.draw_idle()
            plt.pause(0.001)
            last_draw = time.time()

finally:
    process.terminate()
    process.wait()
    print("Lidar test stopped.")
