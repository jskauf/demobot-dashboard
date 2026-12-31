# Follow Person timing

The onboard supervisor requests one decision every 25 ms. The drive service in botbox-pi applies motor targets on its own 25 ms schedule. Browser display and telemetry rates are independent.

| Signal | Target | Behavior |
|---|---:|---|
| UWB | 40 Hz per receiver | Both receivers share block numbers. The Pi keeps 330 seconds of chart data and up to 96 recent records for Follow. |
| Arducam | 30 FPS | Native 1280 × 720 MJPEG with a 20 FPS fallback. The detector takes the latest available frame. |
| Person tracking | 40 Hz | Recheck range, sensor freshness, map clearance and command expiry on each decision. Only distinct camera frames count as identity evidence. |
| Pose | 40 Hz | Integrate odometry and publish position together. Keep the wheel ID and timestamp used for that integration. |
| Wheels | 40 Hz armed, 2 Hz disarmed | Use fractional RPM for odometry and the existing whole RPM values for control checks. |
| LiDAR | 9 / 10 / 12 Hz on the tested C1 | Use the measured scan interval. Repeated decisions do not refresh a scan. |

The rates describe scheduling or capture. Inference can finish less often than the camera delivers frames. The controller may hold motion when readings expire or a map update invalidates its plan.

The motor service reads one complete wheel pair per armed output slot. Full voltage and fault reads stay at 2 Hz. If processing an armed slot causes the motor loop to skip a deadline, wheel polling returns to 20 Hz for two health intervals. Wheel samples keep their acquisition timestamps and stop requests still preempt incomplete reads. The drive status exposes wheel_target_hz, wheel_armed_hz and wheel_overruns. Check the rate using distinct rpm_sample_id values over time.

The ROS motion reader polls the local supervisor on a separate thread with one request in flight. The position timer takes the latest completed reply without waiting. Repeated wheel samples retain their acquisition times. Gyro data expires after 180 ms and wheel speed expires after 700 ms. Position updates between scans use odometry. They do not count as new LiDAR measurements or map corrections.

## Dashboard video

The timed dashboard stream targets 18 FPS at 1280 × 720. Sustained late frames step down to 960 × 540 at 17 FPS and 640 × 360 at 16 FPS. Telemetry delays can skip directly to a smaller stream or 320 × 180 snapshots. All rates are upper bounds. The server limits bytes per second and encoding time per stream, shares encoded frames across viewers at the same resolution and uses the existing simplejpeg installation when available. The native image used for onboard vision never goes through the preview encoder.

With People enabled, browsers that send `X-BotBox-Overlay: async` can display new frames while the previous detection finishes. There is one outstanding display request across viewers. The metadata carries the original frame ID and capture time for the map. Older results are dropped. Legacy clients keep synchronous boxes until reloaded. Compare the displayed FPS over several two-second windows with People enabled, and check frame age across the actual network path after deployment.

## Tagged Follow behavior and rollout

Start supervised Follow with BotBox stationary and the tag wearer standing alone in front, both lower legs visible to LiDAR. Enrollment requires three consistent appearance samples and two distinct recent scans. The two leg clusters must line up with the camera box and agree with both the latest and averaged horizontal tag distance within 28 cm. This check can reject a bystander at a different distance. A bystander at the same distance as an off-camera tag can still be mistaken for the wearer. Confirm enrollment before walking. After enrollment, steering uses the camera and tag as before.

The nominal gap is 1.00 m from the front of the footprint. A stopped follower waits for an additional 15 cm before restarting. While moving, the controller estimates wearer speed from range change and wheel motion. It can lead a consistent outward change of bearing. An optional same-frame hip or shoulder center refines clipped images only after appearance verification. Without a usable pose model or joint pair, the box center remains the bearing source.

In Medium, up to five seconds of verified positions can guide the next bend. The planner checks a short forward lane against current and remembered returns and the occupancy grid. If the direct lane is obstructed, a bounded local search can suggest a different direction. A detour still requires a complete moving sweep, slows the approach and cannot coast after loss. A close obstacle or a corner that would put the wearer out of view can still require a stop.

The controller checks angular coverage in addition to checking for obstacles. It requires a scan less than 200 ms old. It brakes on a gap of 12 consecutive empty one-degree bins in the forward sector, or anywhere outside fixed wheel masks during steering and pivots. Masked sectors supply no evidence of free space. Live obstacle checks, obstacle memory, map checks and the independent stops still apply.

### Losing sight around a corner

In supervised Medium Follow, a clear bend in the retained trail of verified positions (up to five seconds or 64 samples) can trigger one recovery attempt. BotBox brakes first and waits for stationary wheel feedback and at least three distinct empty images. It follows the recorded positions in order, using odometry to keep the trail fixed through small map changes. The tag checks separation only. It cannot provide a new heading or extend the path.

A missing appearance descriptor can preserve the verified trail for up to 220 ms. No unverified points are added. Rejoining requires a verified match on the same track, continuous tag source, plausible displacement and consistent odometry. A gap without reconfirmation cannot start recovery.

The first remaining fix must have a clear LiDAR approach including the flanks. Its maximum distance is the nominal axle-to-wearer gap plus observed displacement along the two fitted legs, capped at twice the nominal gap. Seeing a distant bend does not establish a traversable approach.

Each step needs fresh empty camera images, UWB, wheel feedback, pose and LiDAR. The current occupancy grid and remembered obstacles must allow both the path to the next point and an unrestricted moving sweep. The controller cancels on a blocked path, a map disagreement, a rejected command, a sensor outage, insufficient separation or loss of supervision. A new person detection ends trail motion immediately. Normal pursuit needs confirmation of the original wearer.

An accepted command that expires at the next tick can keep the search pending for a fresh clearance decision. The old command still expires. A proposal with 12 ms or less remaining produces zero motion. Sensor age limits and the original deadline apply throughout. A rejected command or a brake substituted by the supervisor cancels that attempt.

The dashboard shows the current reason. The trace keeps the initial hold in `holdTrigger` and the recovery outcome in `recoveryCause`. Compare `cameraAgeMs`, `scanAgeMs`, `searchLeaseMs`, `leaseMs` and `dispatchHold` to distinguish delayed data from a rejected command. Successful completion leaves BotBox watching for the wearer.

The distance budget includes the approach to the first remaining fix and the full measured path. BotBox checks the next 85 cm or less against the current grid on each command. The deadline accounts for the recorded distance, initial heading, turn angles, wheel dimensions and command limits (0.30 forward and 0.24 steering). It includes a 35% allowance for steering and acceleration plus 700 ms to settle. Sensor refreshes cannot move the deadline. Backtracking, excessive sideways error, wheel travel without corresponding route progress and excessive rotation cancel the attempt. A timeout ends recovery without starting a search.

Within 12 cm of the final recorded point, BotBox brakes before looking about 23° toward the bend, then 23° to the opposite side of the arrival heading, then back to center. If all three quick looks finish without a detection, BotBox stops the wheels again and attempts one full in-place revolution toward the bend. Each leg requires fresh stopped-wheel feedback and a new unrestricted pivot clearance check. An image-edge exit without a recorded bend still allows only the short in-place look.

Only the final full search uses the existing 15 RPM Follow pivot limit. It slows over the last 16° and takes about 9.3 seconds of turning in simulation, excluding the stop before the turn and the earlier quick looks. The earlier looks and trail recovery retain their slower limits. The motor service and its acceleration limit are unchanged.

The full search measures signed change in both odometry and map heading across the ±180° boundary. It commands a stop when either reaches one turn within 0.01 rad. Unexpected reversal, displacement, disagreement, lost supervision, failed clearance or a sensor fault cancels the search. Its independent deadline allows 700 ms to settle plus 125% of the expected turn time at the configured rate. A person detection interrupts the turn for identity checks. Without a match, BotBox stays stationary and watches for the wearer. The full turn never repeats on the same loss. Actual stopping travel depends on the drive.

Test both turns in simulation with `node --test test_follow_corner.cjs test_follow_pursuit.cjs`. Before a live test, verify the recorded path and measured turning clearance in a supervised space. Check `tracing`, measured wheel travel (`trailProgress`), `trailLength`, `trailRemaining` in meters, `trailBudgetMs` and `searchLeg` in the trace. Leg 4 is the full turn. `searchDegrees` reports its measured progress from odometry. The last wearer timestamp stays fixed during recovery and no live person dot is inferred from the trail. The simulation supplies synthetic detections. Check real camera blur, detection cadence, stopping angle and correct wearer reacquisition on hardware in both directions before relying on the faster search.

Install the matching versions of web/map.js, follow_runner.js, follow_service.py and person_detector.py together. With the robot parked and disarmed, back up the map, check the existing OSNet and optional yolov8s_pose_h8.hef models, and verify camera, tag, pose and clearance data before any supervised movement. Compare camera age and control intervals against the previous build, especially on clipped frames. Check slow walking, stopping, a clear bend, both image edges and reacquisition with a second person. Review trailSize, detour, wearerMps, wearerYawRate, steeringLead and searching in the Follow trace.

## C1 speed control

After testing the actual scanner, enable the tested modes in the device-local `lidar_rates.json` with `{"controller":"c1-serial","tested":["D","F"]}`. The reader checks the C1M1 model, firmware 1.02 and motor limits before sending serial RPM commands. An absent configuration or a mismatched sensor leaves the scanner at its native rate.

A disarmed robot at zero wheel speed for three seconds requests 9 Hz. Arming requests 10 Hz. Sustained wheel speed of 35 RPM or a 16 RPM difference between wheels requests 12 Hz after 350 ms. The fast mode stays active above 26 RPM or a 10 RPM difference, then returns to normal after 1.5 seconds below both thresholds. Stale wheel feedback requests 10 Hz immediately.

The dashboard reports the median measured RPM from five scan periods separately from the target. Four of five intervals must agree within 4.5%. After two seconds without confirmation the controller retries an optional rate once, then disables that mode and requests 10 Hz. If two retries at 10 Hz fail, switching stops for that reader session. Check `rateVerified` and `measuredRpm` in `/api/telemetry` before assuming the scanner reached its target.

## Checking a release

Use `python3 -m unittest discover` and `node --test test*.js test*.cjs` with the dashboard dependencies installed. ROS transform tests require the mapping image. Private map captures are optional. The drive and Follow tests use simulated motors.

Inspect `/api/follow/trace` during a supervised session for per-decision timing, held commands and camera age. Use `/api/uwb` to check receiver timestamps and block numbers. Check frame IDs in telemetry for camera cadence, since a browser preview can run more slowly.

## Onboard control and operator display

The existing demobot-dashboard unit launches the Pi supervisor in dashboard.py and a separate web_gateway.py process for HTTP, map rendering, camera previews and live streams. The supervisor owns sensor freshness, localization, authorization, drive arbitration, the operator WebSocket and command expiry. The dashboard UI still sends operator actions and the existing Follow and scan supervision heartbeats. If the gateway exits, the supervisor stops active sessions. Stopping the systemd unit still closes the supervisor and mapping.

The production route runner uses the private control socket for layout, fresh sensor snapshots, grids and guarded commands. The planner worker has a separate connection so an occupancy transfer cannot queue behind a wheel request. Waypoint routes and Home target 40 Hz. Spoken distance moves keep their 20 Hz ramp. The scheduler allows one decision at a time, waits for its reply and yields for I/O before a fresh decision on overrun. It never replays missed timer slots. The loopback HTTP fixture is available to standalone tests. A failed production exchange is never retried over HTTP.

ROS uses the same local channel through the existing read-only /app directory mount. The public web server does not accept internal ROS uploads. Motor status polling and commands use the private motor channel. The dedicated botdrive thread continues to ramp and apply targets at 40 Hz independently. Low-rate configuration, arming and emergency Stop retain the existing drive API.

Install the matching botbox-pi drive service and dashboard together while parked and disarmed. The two services and ROS user must share the same user ID. Each service owns its private .onboard directory with mode 0700 and socket with mode 0600. The ROS mount must include the directory. Keep these runtime files out of version control. After startup verify drive state, consecutive scan and wheel sample IDs, a valid pose, the loaded map and the live view before any supervised testing.

### Scheduling and background work

Waypoint and Home decisions use a monotonic 25 ms schedule. The next interval can recover up to 2 ms of timer delay. A decision that takes a full period, or an entire missed slot, resets the schedule. Each decision still waits for the previous acknowledgment. Voice distance moves keep their start-relative timing.

The floor_revision.py process computes proposed occupancy updates. Only the supervisor can publish them. A pending sweep can be replaced by a newer one. Publication requires a fresh scan, verified localization, an unchanged map session, reset ticket, source grid, existing edits and current grid. After a worker failure the next worker starts from committed edits. Live obstacle checks stay independent of that worker.

The detector has a single reader, one active request and one replaceable pending frame. Its 85 ms caller deadline is separate from the worker health timeout. The reader drains delayed replies and verifies generation, source frame and request number. Private identity features stay scoped to their caller. Check the periodic Detector timing logs for late frames, queue delays and restarts separately.

### Timing measurements

The route trace records monotonic lockWaitMs and motorRoundTripMs durations, cmdSeq and acceptedMonoMs, motorReceivedMs and motorLockMs, plus outputCmdSeq, outputTickMs and outputWriteMs. Motor receipt, lock, acceptance and output timestamps are absolute same-host monotonic milliseconds. Match outputCmdSeq to cmdSeq across replies, since a response can describe the previous target's output. An unchanged RPM can require no new CAN write. A missing match does not demonstrate a stop. The wall clock time_ms field is separate.

For timing analysis pair an interval with the preceding cycle's decisionMs and sendMs. readMs is already included in decisionMs. The nominal waypoint interval is 25 ms. Track the 95th percentile and the fraction exceeding 90 ms against the previous 20 Hz runs. Faster decisions still use the original sensor timestamps. These metrics do not alter safety deadlines.

The private runner also records microsecond timestamps. For each snapshot and command, compare EnqueuedUs, WriteUs, ReplyUs and ResumeUs on the runner clock. ReceivedUs and ReadyUs bracket handling on the supervisor clock. OutsideUs subtracts the supervisor duration from the runner's write-to-reply duration. It includes socket handling and process scheduling. Use differences on the same clock, since monotonic origins can differ between runtimes.

For commands, QueuedUs, LockedUs, ValidatedUs and AckUs split the supervisor interval. The last interval includes drive arbitration and the motor exchange. Compare it with motorRoundTripMs after converting units. The next row reports previousTraceUs and previousPublishUs as durations, and previousEndUs as a runner timestamp. Compare previousEndUs with tickStartUs to see the remaining gap. Never correlate across a missing sequence number.

Subtract schedulerDueUs from schedulerStartUs to measure timer delay. Compare previousWorkUs and skippedSlots with the nominal period. Snapshot and command HandlerCpuUs are thread CPU durations. FirstUs marks the server's first read, and PriorWriteUs can refer to the preceding profiled reply on that socket. The motor exchange adds motorSendUs, motorReadyUs, motorReplyUs and motorDecodedUs. Compare changes in driveTicks and driveSkippedSlots within the same drive generation.

CPU statistics are sampled once per second. Count each cpuSampleMs once. cpuBusyPct spans the whole Pi, cpuPeakCorePct reports the busiest individual core and cpuSupervisorPct measures the supervisor process relative to one core. A value above 100 for the process is possible.

For map handoffs compare requestedMapId with gridId. Grid request and acceptance timestamps are independent. Check gridRequestedId against gridId before subtracting them. Plan timestamps refer to the last accepted plan and identify its planGridId.

Run python3 -B -m unittest test_onboard test_map_display test_trail_decoder test_route_startup and node --test test_route_schedule.js for focused regressions. The optional BOTBOX_WAYPOINT_INTERVALS input enables replay of the recorded interval CSV. All transport tests use simulated targets.

## Waypoint loop return and LiDAR timing

A returning loop can now continue a clear, already moving straight approach toward a 2 cm braking target before pivoting. The lateral corridor remains 3 cm. Predicted coast and the closest point on the approach can end the crawl sooner. A completed loop still requires the original 5 cm radius and 5° heading tolerance. A small miss during final alignment brakes first and checks new wheel, scan and pose observations. A persistent miss requires a new plan. A stopped robot with unstable observations times out. The extra approach does not apply to ordinary waypoints, voice moves or Follow.

On a direct Slow return, a small projected sideways miss can use a checked arc before the parking zone. The controller checks the current grid, raw returns, projected points, remembered obstacles, wheel state and braking margin. Near the goal it checks the straight capture line before entering the arrival circle. If the map is loading without an existing valid crawl approval it holds still until a fresh plan is available.

Arrival needs stable wheel odometry and a complete sweep starting after the first stopped wheel report. Heading fluctuations share a bounded settling deadline. Four seconds after a successful loop the supervisor can log a read-only `Waypoint settled` sample. The check skips stale, moving or reset sessions. The reported odometry changes are net differences. The check cannot restart a route.

On the first leg of a new loop, the supervisor keeps up to five fresh, timed sweeps from the stationary start. The four-second observer compares at least three distinct parked sweeps at each end in the same map session. It uses the forward 140° sector, matches in both directions and rejects weak or changing views. Only the observer fits points. A new route or reset discards the pending observation.

Read `homeCheck` on `/api/route/status` or in the settled log. It reports the original arrival and settled map distances, scan distance and heading error, difference between the two position vectors in centimeters, and the smaller fraction of matching points in the two directions. The state is `review` if either estimate falls outside 5 cm or 5°, or they disagree by more than 1.5 cm or 1°. An `inconclusive` comparison lacks usable evidence. The field can be absent before the timer, on interrupted or non-loop routes, or without fresh parked telemetry. The comparison changes neither localization nor completion. Its estimate comes from the same LiDAR as the map. A marked start is the independent accuracy check.

The sensor bridge uses original SDK sample indices, the measured sweep period and a short window of wheel and gyro odometry to express moving returns at the sweep midpoint. It uses the original sweep if timing or motion is unreliable. Live obstacle detection and the raw ROS scan retain the measured points. The motion window and indices are only included on the private sensor bridge. Each 100-scan summary includes a deskew count.

For planning and display, `lidar.scan_odom` is the interpolated chassis pose at acquisition midpoint in the current reset epoch. The same scan can be used across multiple controller ticks without moving it with the wheels. Map corrections still apply to the whole measurement. When timing or odometry is unavailable, the consumer retains the measured returns and falls back to the current pose.

The mapping bridge keeps up to five intermediate odometry samples during an outstanding pose upload. Only ordered observations between delivered poses in the same reset session enter the history. They cannot update live pose freshness. Midpoint interpolation permits an 80 ms gap between plausible observations without extrapolation. Beam deskew retains its 60 ms gap limit.

For private route snapshots, the runner advertises the last sweep it holds on that connection. Only the immutable point array can be omitted, and only for a matching reset ticket, scan ID, timestamp and count. The runner rejects a mismatched reference, discards the connection and requests the full array on reconnect. All remaining fields are sent every cycle. Compare `snapshotBytes` (JSON body length) and `snapshotReused` with tick intervals in a normal onboard trace. The trace retains full points. Use the status endpoint for observation to avoid a second high-rate telemetry reader.

Route traces include the latest map-to-odometry transform in `mapping.map_odom` with its TF timestamp. This stamp may be in the future. The mapping logs associate map pose messages with the original scan ID and acquisition time only on an exact timestamp match. Absence of a matching pose message cannot establish that a scan was rejected.

For offline regression use `node --test test_route_controller.js test_waypoint_arc.cjs test_route_trace.js test_route_link.js` and `python3 -B -m unittest test_lidar_motion test_lidar_rates test_control_timing test_home_scan test_onboard`. The route regression applies measured frame changes at their observed turn angles while simulating wheel delays of 100, 150 and 200 ms.

For activation, compare installed files with the tested revision, run the Pi and mapping-image tests, and back up the active map while parked and disarmed. Install the mapping module with both bridges and the route code. Restart the onboard controller and mapping services together. Confirm the original sensor topic, mapping scans and map position before a supervised test. Compare final distance, heading, extra pivots and settled position against a physical floor mark.

## Travel calibration and drift monitoring

The controller observes motion on a low-priority thread with a one-frame queue. See `localization.alignment` in the map status API and `Travel alignment` in the controller journal. The worker has no drive access. Map identity, reset ticket and mapping process must match before the bridge accepts an estimate. On startup or after a reset, calibration starts empty.

* Each calibration pair uses two independent groups of five synchronized scans. The first estimates use forward stretches of about 55 cm. Once the estimate stabilizes the target span increases to 90 cm. The observer registers the two clouds in both directions and checks additional initial offsets. It rejects weak overlap, degenerate geometry, implausible motion, ambiguous fits and disagreement between fit directions.
* The median of recent accepted observations supplies a direction correction after two consistent measurements. The last seven pairs are eligible for up to five minutes. The effective angle can include wheel alignment, sensor alignment or slip. It does not overwrite the mount in `geometry.json`.
* `travelDeg` is the requested angle in degrees. The bridge subtracts it from the direction of new forward displacement, with a 2.5° bound and a slew limit of 0.8° per second. The contribution tapers during turns and drops out on reverse, pivot or stale wheel or gyro input. The bridge times out a stale request. The heading, existing positions, scan bearings and saved floor remain in the current frame. Route traces include `raw_odom_pose` for a separate uncorrected reference and `travel_bias` in radians for the contribution used on that update.
* A local floor comparison proposes an offset from five scans and evaluates it on the next five. `lateralCm` is the proposed sideways offset. `growing` indicates a recurring increase over roughly 1.25 m of travel. A sustained offset beyond 10 cm also sets `protectMap`, temporarily suspending persistent floor edits while fresh. Live obstacle checks continue. These proposals cannot move the robot, overwrite its position, clear a safety condition, or invoke global recovery.
* The direct Slow waypoint controller eases into a verified steering correction and caps further steering increases during a grid handoff. Stale telemetry, stop requests, obstacles and failed clearance checks keep their immediate effect. The raw SLAM pose remains authoritative for navigation and arrival.

Run `python3 -B -m unittest test_scan_alignment test_live_position test_position_guard test_mapping_tf` and `node --test test_waypoint_arc.cjs test_route_controller.js test_route_trace.js`. The ROS mapping image is required for TF tests. For a deployment, install both new Python modules alongside the matching controller and mapping bridge while parked and disarmed. Back up the floor first. Verify fresh gyro data, synchronized scans, zero commanded motion, unchanged raw positions at rest, and the correct saved floor after restart. A measured straight run and a marked start are required to establish physical accuracy. Compare opposite travel directions and check whether corrections remain stable across multiple runs.

## Onboard voice processing

The voice listener runs when an operator enables voice control or selects **Mic test only**. Use Mic test only to check recognition with no voice drive authorization. A standalone wake in control mode can cause an acknowledgement movement. An inline spin or distance command needs an exact wake and the complete command. Distance moves require Slow and a verified position. For a selected route say “Hey BotBox”, pause for the wake, then say “follow waypoints” or “go to waypoint”.

The six-channel ReSpeaker supplies processed speech on channel 0. Raw microphones and audio playback are excluded. The listener reads 20 ms frames, tracks a low percentile of recent levels as the noise estimate and watches for clipping. A quiet interval of about 300 ms can finalize a complete phrase. Background noise or an incomplete phrase can delay the final result. The displayed delay is the estimated quiet tail, excluding acoustic processing, motor response and braking. The Mic and Noise meters show the processed signal and estimated background, respectively.

Three Vosk recognizers share one acoustic model on the Pi. A dedicated keyword recognizer checks standalone wakes. The command recognizer must finalize and validate a whole movement request, including individual word timings and confidence. Only the Stop recognizer can interrupt on a partial. Stop or Cancel clears the current wake, interrupts the acknowledgement or spin, and can cancel the voice session’s own move or waypoint route. A manual route remains under manual control. Speech can be missed. The physical E-stop remains essential.

Run `python3 voice_diagnostics.py --recent` on the Pi for the latest 32 metadata records. The listener keeps a rotating pair of owner-only 256 KiB logs in `~/.local/state/botbox-voice`. Metadata includes event type, timing, confidence, command category, interruptions and audio gaps. The log omits audio, transcripts and drive credentials. Live recognition text is available during a session with `python3 voice_diagnostics.py PID`. Session counters on the web page count recognizer decisions, including wakes. They do not confirm motion.

Offline checks use `python3 -B -m unittest discover -p 'test_voice*.py'` and `node --test test_voice*.js`. Install voice_detection.py, voice_listener.py, voice_service.py, voice_diagnostics.py, web/app.js and web/index.html together. Existing Vosk 0.3.45 and the small US English model suffice.

### Full map demand and scheduling

The SLAM mapper targets one full 1 cm occupancy grid every four seconds while subscribed. Rebuilding a large floor can delay matching new scans, so use the sweep timestamps and pose corrections to check latency. The controller still checks live returns every cycle, and the floor worker can publish changed cells between full rebuilds. The dashboard can take longer to show a newly loaded floor.

The mapping bridge keeps the full ROS occupancy grid subscribed while armed, moving, resetting, loading or missing current feedback. When disarmed with fresh zero wheel speed, a stationary gyro and two matching accepted grids, it can release the full-grid subscription. The floor worker continues incorporating current LiDAR observations. Scan matching, pose updates, transforms and local obstacle checks do not depend on that subscription. An accepted pose, movement, arming, expired feedback or a map operation restores demand. A periodic refresh requests a fresh publication at least every 12 seconds while idle. The wake subscription uses volatile durability to avoid consuming an old latched grid.

On Linux with at least four allowed CPUs, SLAM, the floor revision worker, position worker and trajectory preview worker use all permitted CPUs except the highest-numbered one. The dedicated route socket reader uses that last CPU for the lifetime of its connection. Other clients, pose collection, motor I/O and Stop retain their normal scheduling. Smaller CPU sets and platforms without affinity support use the default scheduler.

The supervisor passes the latest scan and its synchronized pose to a private position worker. That process runs the same wall checks, travel calibration, extension learning and drift search. Its socket carries one request at a time. The supervisor checks the map session, scan ID, timestamp and age before publishing a result. Unavailable results cannot verify a correction. Frozen extension cells are combined with the matching prior preview on the parked save thread. Navigation and proximity checks continue to use the live sensor stream independently of the worker.

The route trace includes snapshotSampleLockUs and commandSampleLockUs. These sum the measured sensor lock acquisition intervals during the corresponding exchange. channelRunqueueUs is the Linux cumulative runnable delay of the latest profiled channel thread, sampled off the control path about once per second. Compare consecutive samples only for the same channelTid, once per cpuSampleMs. These counters cannot assign a particular per-second delay to an individual request.

### Waypoint timing budget

The 40 Hz waypoint loop targets 25 ms. Count any start-to-start gap of 50,000 microseconds or more as a miss. Use the monotonic controlIntervals, controlMaxUs and controlMisses50ms counters in the final runner summary. This includes the decision that ends the run. Individual trace rows can be dropped under storage pressure, so only subtract tickStartUs across adjacent sequence numbers. Voice moves use a separate 20 Hz scheduler. Neither counter measures skipped motor refresh slots.

The optional Linux scheduling hint requests a 300 µs fair scheduling slice for the main runner thread and the profiled supervisor channel. This preserves priority, policy and allowed CPUs. The existing supervisor channel CPU preference still applies. Unsupported configurations keep their original slice. This is a latency hint, with no hard bound on scheduling or interpreter contention.

Compare snapshotWriteUs and commandWriteUs to their corresponding WriteReturnUs fields to measure time inside the socket write call. A receiver can already be running before write returns. For elapsed-time attribution, compare WriteUs directly to FirstUs without adding the duration of the write again. In a long cycle compare handler CPU time, lock wait, time between motorSendUs and motorReadyUs, and the remaining time to commandResumeUs. The next record also carries previousTraceUs, previousPublishUs and previousEndUs. No diagnostic changes drive authorization, motor refresh, Stop, command expiry or obstacle checks.

### Camera and range isolation

The supervisor starts perception.py as a separate interpreter. It owns camera acquisition, exposure warm-up, detection requests, both UWB serial readers and range history. The worker inherits the background CPU mask on supported hosts. The gateway sends camera and UWB GET requests to the private perception.sock directly. The ROS bridge sends JPEG reads there too. The socket serves only those reads. Drive authorization, Stop, wheel feedback, LiDAR and proximity checks stay in the supervisor.

A dedicated thread exchanges one request at a time with the child on an inherited socketpair. It sends the minimum drive status for the parked camera check. With Follow disabled the reply is a frame ID and generation. With Follow enabled the reply also includes the latest camera observations and small range window. The waypoint loop never reads that socket. Follow reads a replace-only local cache and retains the sensor timestamps. An outstanding response cannot cross a Follow session change. A stalled or unavailable worker expires its observations after 150 ms or sooner if a sensor's own deadline expires.

On restart verify camera delivery, both serial links, the mapping pose, fresh ROS samples and disarmed motor state. Do not infer successful positioning from the map image alone. An online USB link can report radio timeouts if the handheld tag is absent.

### Full-floor mapping and control scheduling

The SLAM launcher defaults to a single OpenMP thread and passive waiting. It respects explicit environment settings and scopes these defaults to the map process. Ceres and ROS can also create their own threads. The entire saved graph and the existing solver, scan rates, obstacle checks and grid publication settings remain in use. A 128 MiB stack limit lets the mapper deserialize large saved graphs that exceeded the 8 MiB default.

On Linux with at least four eligible CPUs, the route runner's main thread and its dedicated supervisor channel use the CPU excluded from the bulk workers. The runner is adjusted after its planner has started. Both control threads stay under normal scheduling. Compare the interval counters and the motor history independently. A late planner decision does not imply a missed motor output slot.

While armed, the drive service schedules the battery voltage read halfway between the 2 Hz fault reads. A missed battery window waits for the next available feedback slot and never delays the next fault poll. While disarmed and when confirming Stop the driver still polls both together. The public drive status reports last_feedback_overrun after a feedback overrun. Its microsecond fields include time waiting for CPU as well as time on the CAN bus.

### Waypoint timing and pose publication

On a four-core Linux host the waypoint runner limits its existing helper threads
to the background CPU set after launch. Its main thread and the supervisor's
private request channel retain the control pair. Other processes and the Stop
channel retain their allowed CPU masks. There is no real-time policy change.

The mapping handler invalidates the shared decision before recording each pose.
After releasing the sample lock it tries to publish that pose immediately. A
busy writer triggers the normal worker instead. A single generation check
covers the current sensor sample, scan midpoint anchor, clearance proof and
pose. Only encoded immutable sweep and floor fragments can repeat. The reader
still requires a verified snapshot under 25 ms old and can request a fresh one
over the local socket. The trace reports slotPoseWrites and slotScanReuses.

The private control connection retains its bounded reply timeout between
messages. The motor client waits for readiness only when its nonblocking socket
would block. The same 300 ms exchange deadline covers partial transfers.
Every command still requires one complete acknowledgement before another
command. A failed transfer closes the connection without replay.

Compare adjacent tickStartUs values and attribute each interval to the earlier
row. Compare sharedMiss, sharedSnapshot, commandResumeUs minus commandEnqueuedUs,
and motorDecodedUs minus motorSendUs. Match the interval with the CPU window
ending at cpuSampleMs. Consecutive channelRunqueueUs differences are meaningful
only within the same channelTid. Compare the motor slot counter separately.

## Battery monitoring and automatic Home return

Tap the voltage in the header for battery details above Wi-Fi health. The
motor controller reports loaded voltage at 2 Hz. A 30-second trend becomes
available after ten seconds. The dashboard shows delayed readings separately.
The header shows an approximate percentage in five-point steps using an
[8S LiFePO₄ resting voltage table](https://energy.ecoflow.com/au/blog/lithium-battery-voltage-chart).
Charging can raise that estimate and motor load can lower it. The voltage
reading cannot establish exact charge or remaining driving time. The estimate
is display-only and never controls movement.

The prototype wiring diagram specifies the [BatterySpace CU-J894-V1](https://www.batteryspace.com/custom-lfp-26650-battery-pack-25-6v-6-6ah-169wh-16a-rate-15-8.aspx)
(8S2P LiFePO₄, 25.6 V nominal, 6.6 Ah, 29.2 V maximum charge). The controller
reports bus voltage and cannot detect a substituted pack.

Use the 8S LiFePO₄ motor policy in botbox-pi, documented in
`botdrive/OUTPUTS.md`. The defaults are initial operating thresholds for
this robot. Validate them against real pack behavior under load.

| At or below | Required duration | Action |
| --- | --- | --- |
| 25.8 V | 3 s | Show a persistent low-battery warning |
| 25.4 V | First reading | Block new arming |
| 25.4 V | 2 s | Brake, then divert an eligible active Slow waypoint route or disarm |
| 23.6 V | 1 s | Stop and disable drive, including a return in progress |
| 22.4 V | First reading | Stop and disable drive immediately |

Only a Slow waypoint route started from the dashboard can divert. At route
start the Pi records the verified floor identity, map ticket and dashboard
Home. A route start point may be different. Manual, voice, Follow, scan,
Medium and Fast sessions stop at reserve. A parked robot never arms itself.
The dashboard tab and network connection are outside the control loop.

The existing runner brakes and waits for fresh zero wheel speeds and a new
LiDAR revolution. Its private arm session and owner must still match. The
controller retires the original plan, retains measured obstacles and requires
a full path to the exact Home point. An alternate endpoint cannot count as
Home. Normal scan, localization, E-stop, ultrasonic, stall and clearance
checks stay active. The handoff expires after five seconds and the entire
diversion after three minutes. Arrival requires stopped wheels, consistent
odometry and a new scan within 15 cm of Home. Stop cancels the return.
The original route never resumes automatically.

On stale motor voltage the motor service stops independently at two seconds.
A reserve or critical latch clears after 15 seconds above 26.4 V while
stationary and disarmed. The latches are held in memory for the current
motor-service instance. Restarting requires a fresh voltage before arming.
Motor shutdown does not remove power from the Raspberry Pi.

Install the matching motor and dashboard versions together while parked and
disarmed. The motor service needs both `botdrive.py` and `battery_policy.py`.
The dashboard needs `battery_guard.py` alongside the updated route and web
files. Check the root `battery` object on `/api/telemetry` and confirm that
`drive.volts_sample_id` advances while parked. A legacy motor service can
only supply the voltage display. Verify Home and position after restart.
