# BotBox Mac dashboard transport

The per-user Mac dashboard LaunchAgent runs the Go binary in the existing
botbox-ts directory, with its existing ssh-config and userspace tailnet.
The browser stays on http://127.0.0.1:8090/. The host and raw query are
preserved so the Pi can check the original origin and ordered API arguments.

* Control POST requests and the direct 8092 drive WebSocket share one SSH
  connection. The proxy does not queue or retry drive requests.
* Live sensor events and telemetry snapshots use another SSH connection.
* Bulk map, UWB chart and asset requests use a third connection.
* Standalone preview requests have an independent fallback connection.
* Each current dashboard camera stream starts its own SSH session to the
  Pi's ~/.local/share/botbox-link/paced_video.py. It only reads the existing
  public JPEG endpoint on the Pi's loopback interface. There is no new Pi listener.
  The sender scales and encodes each image once using simplejpeg with a Pillow
  fallback. A separate worker fetches people overlays at most once every
  150 ms and retains the original camera frame and timestamp.

The Mac acknowledges each whole packet flushed to the local HTTP socket.
That measures transport, not browser decoding. At most three packets can
be outstanding per session. The Pi waits for acknowledgments
between deadlines and skips capture when all three credits are in use.
A single 17.5 FPS clock limits catch-up after a stall. The sender starts
at 640×360, changes JPEG quality first and allows higher resolutions on
stable links. A 320×180 fallback and slower cadence protect controls if
congestion persists. Per-mode byte budgets and a 24% encoder-thread CPU
budget can also reduce preview cadence. The browser independently checks capture time and telemetry.
The link cannot guarantee coverage or any minimum rate.

Run tests with go test ./... and python3 -m unittest test_paced_video here,
plus node --test test_people_ui.js in the parent. Build with go build -o
dashboard-link . and install next to the Mac ssh-config. The dashboard
launcher changes into that directory before executing ./dashboard-link.
For read-only staging, pass -http 18090 -ws 18092. Only switch listeners
when parked and disarmed. Keep the previous dashboard launcher for rollback.
A new dashboard session uses the current Pi helper and web/app.js. No
controller, mapping or motor service restart is required.

The CircuitLaunchFiber connection on BotBox uses NetworkManager Wi-Fi
powersave value 2 (disabled). The previous setting was default. This is
independent of the tunnels and may increase idle battery use.

## Wi-Fi health

Install wifi_health.py beside paced_video.py on BotBox. The Mac serves
/api/wifi-health from one shared sampler. Only the dashboard's same-origin
requests with X-BotBox-Wifi set to 1 activate it. Sampling stops after 10
seconds without a viewer. The first SSH exchange warms the link and seeds
the counters. After that the panel updates once per second and readings
older than 2.5 seconds expire. The last minute of graphs lives in the page.

Send and receive are from BotBox's perspective. Traffic is the change in
wlan0 byte counters over the sample interval. Link speeds are radio rates,
not an available-bandwidth estimate. Round trip is the time from the Mac
requesting a sample to receiving it, including the Pi reading its radio.
Failed sends use the kernel's wireless retry-limit counter. Health labels
are display hints and do not change vehicle behavior.
