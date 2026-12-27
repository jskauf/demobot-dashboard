# Follow Person timing

The onboard supervisor requests one decision every 25 ms. The drive service in botbox-pi applies motor targets on its own 25 ms schedule. Browser display and telemetry rates are independent.

| Signal | Target | Behavior |
|---|---:|---|
| UWB | 40 Hz per receiver | Both receivers share block numbers. The Pi keeps 330 seconds of chart data and up to 96 recent records for Follow. |
| Arducam | 30 FPS | Native 1280 × 720 MJPEG with a 20 FPS fallback. The detector takes the latest available frame. |
| Person tracking | 40 Hz | Recheck range, sensor freshness, map clearance and command expiry on each decision. Only distinct camera frames count as identity evidence. |
| Pose | 20 Hz | Keep up to 700 ms of recent poses to match camera exposures. |
| LiDAR | 10 Hz | Use timestamped scans. Repeated decisions do not refresh a scan. |

The rates describe scheduling or capture. Inference can finish less often than the camera delivers frames. The controller may hold motion when readings expire or a map update invalidates its plan.

## Checking a release

Use `python3 -m unittest discover` and `node --test test*.js test*.cjs` with the dashboard dependencies installed. ROS transform tests require the mapping image. Private map captures are optional. The drive and Follow tests use simulated motors.

Inspect `/api/follow/trace` during a supervised session for per-decision timing, held commands and camera age. Use `/api/uwb` to check receiver timestamps and block numbers. Check frame IDs in telemetry for camera cadence, since a browser preview can run more slowly.
