# Integration test runbook (2026-12-03)

[Orientation](orientation.md) · [Racket-input slice](s1-racket-input.md) · [v0.4 proposal](../proto/motion_v04.proto) · [v0.3 pinned copy](../proto/motion_v03.proto)

**Status:** the Pi node, the proposed v0.4 Pi <-> Unity messages and the simulators are implemented and checked on a host (CTest plus a localhost smoke test). The v0.4 contract is a **physics sub-team proposal of 2026-12-02**; the game team confirms or changes it at this test. It is not centrally agreed. Nothing has run on the Pi 3, on Wi-Fi or against the real ESP32 and Unity yet.

## Roles (answers of 2026-12-02)

- Unity owns ball, collision (hits), serves, avatar movement, scoring and the match. It runs at frame rate (about 60 fps).
- The Pi sends the racket pose (grip position, orientation) and a serve observation per controller sample and routes Unity's answer back to the controller as feedback. It never decides a hit.
- Every controller sample gets exactly one `feedback_result` (the controller team journals per sample).
- No clock synchronization between Pi, controllers, camera and Unity. Control commands are undecided and not implemented.

## Network and ports

| From | To | Port | Message | Format |
| --- | --- | --- | --- | --- |
| ESP32 (port 41001) | Pi | UDP 41000 | `controller_input`, 200 Hz | motion.v03 (controller firmware, unchanged) |
| Pi | ESP32 source endpoint | (datagram source, 41001) | `feedback_result`, one per sample | motion.v03 |
| Camera laptop | Pi | UDP 41020 | `skeleton_frame`, `frame_status` | motion.v03 (optional) |
| Pi (port 41051) | Unity laptop | UDP 41050 | `racket_input` per sample, `pi_status` every 100 ms | motion.v04 (proposed) |
| Unity | Pi | UDP 41051 | `input_result`, one per `racket_input` | motion.v04 (proposed) |

One Protobuf `Envelope` per UDP datagram, at most 1200 bytes. Open these ports in any firewall (Windows: allow inbound UDP 41050 for the Unity laptop).

## Build on the Pi 3

64-bit Raspberry Pi OS (Lite), native build, no external libraries:

```sh
sudo apt install -y build-essential cmake git
git clone git@github.com:motion-tennis/motion-tennis-physics-engine.git
cd motion-tennis-physics-engine
git fetch origin
git checkout task/adr0014-pi-racket-input     # branch on origin
git checkout <commit>                          # the exact commit noted in the handoff
git log -1 --oneline                           # record it with the test evidence
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j2          # -j2: the Pi 3 has 1 GB RAM
ctest --test-dir build --output-on-failure
```

The simulators need Python 3 and two packages (on the laptop and, if used there, on the Pi):

```sh
python3 -m venv .venv && . .venv/bin/activate      # Windows: .venv\Scripts\activate
pip install -r tools/requirements.txt
```

They generate the Python Protobuf code from `proto/` at start, like the controller's `udp_receiver.py`.

## Starting the pieces

```sh
# Pi node. --controller ID:SLOT:PERSON:HAND per controller (PERSON 0 = no camera).
./build/pi_node --unity-host <unity-laptop-ip> --controller 1:1:1:R --controller 2:2:0:R \
    --journal pi_journal.csv
# Fake Unity on the laptop (reference implementation for the game team).
python tools/fake_unity.py --hit-every 2          # keys: h = hit, m = miss, q = quit
# Fake controllers (two IDs, 200 Hz each) towards the Pi.
python tools/fake_controller.py --pi-host <pi-ip> --ids 1,2 --serve-every 4 --journal ctrl.csv
# Fake camera (one person, moving right wrist) towards the Pi.
python tools/fake_camera.py --pi-host <pi-ip> --rate 30
```

Other `pi_node` options: `--unity-port`, `--unity-listen-port`, `--controller-port`, `--camera-port`, `--result-timeout-ms` (default 40), `--cue-cutoff-ms` (default 40), `--shoulder-width-m` (default 0.40), `--grip-forward-m` (default 0.35), `--duration-s`, `--quiet`. It prints a counter line every second. On Ctrl+C or at `--duration-s` it stops admitting samples, answers every open sample once with `TIMEOUT` (no cue) and prints the final line. Stop the publishers (controllers, simulators) first and wait until the counter line shows `open=0` before reading final counters. `replies` counts local UDP sends; verify delivery with the controller journal or trace. Repeated datagrams of a transaction are not answered again (`dup` counter). The ESP32 firmware sends to the address in its `app_config.h` (`APP_RECEIVER_IPV4`); set it to the Pi.

## Live dashboard (optional diagnostics)

`tools/pi_dashboard/` is a passive web dashboard on the Pi: open `http://<pi-ip>:8080/`. It shows which devices are connected or missing (with the IP and port each must target), the live message flow, decoded messages, per-transaction timing legs from kernel timestamps (Pi in, Unity round trip, Pi out, Pi total against the 40 ms Pi timeout and 50 ms ESP32 expiry), Wi-Fi quality per controller (rate, jitter, gaps, reordering, relative one-way delay) and the decoded `pi_status`; statistics export as JSON/CSV for the evidence. It is **outside the Pi path**: it only captures packets (AF_PACKET, receive-only, BPF-filtered), never sends to or binds ports 41000/41020/41050/41051 and does not influence `pi_node`. It runs as the systemd service `motion-dashboard` (Nice=10, CAP_NET_RAW only). Process control (verified on the Pi 3 on 2026-12-10 with simulators, not yet with a real ESP32 or Unity): the Setup tab can start, stop and restart `pi_node` as the systemd service `pi-node` (not enabled at boot; arguments from validated form fields; evidence `~/evidence/<stamp>-console.log` and `-pi_journal.csv` as with a manual run), and **Run demo** starts `pi_node` with `--unity-host 127.0.0.1` plus `fake_unity`, `fake_controller` and `fake_camera` on the Pi (`motion-sim@` units, Nice=5; marked SIMULATION and "(sim)" in the UI). Only process control is active; the capture stays passive and `pi_node` is unchanged. Starting `pi_node` by hand still works; the dashboard then shows it as "started in a terminal". With **Simulation runs on: This laptop** the simulators run on the laptop with the browser instead, to take the load off the Pi: start `.venv/bin/python tools/sim_agent.py --pi <pi-ip>` there first (listens on 127.0.0.1:8765 only, answers CORS only for the dashboard origin, starts only the three simulators with validated options). Checked on 2026-12-17 with Chrome from the laptop on fhooe Wi-Fi and the Pi on wired LAN: the demo started and stopped from the page, Pi CPU about 85 % idle during the demo; Pi in / Pi out p99 under 1 ms, Unity round trip p99 about 35 ms over that Wi-Fi path. Install with `tools/pi_dashboard/install_on_pi.sh`. Cost on the Pi 3: about 25-35 % of one of four cores at 2 x 200 Hz. If the Pi is short of CPU, stop it with `sudo systemctl stop motion-dashboard`. See [its README](../tools/pi_dashboard/README.md).

Note seen with it on Wi-Fi: controller datagrams arriving out of order are treated by `pi_node` as repeated keys (counted `dup`) and get no reply, so the controller counts them as timeouts.

## What the game team implements

1. Listen on UDP 41050 and decode `motion.v04.Envelope` (generate code from `proto/motion_v04.proto`; C# with `Google.Protobuf` works). Check `major == 0`, `minor == 4`.
2. For **every** `racket_input`, send exactly one `input_result` to the Pi's IP on UDP 41051, also when the input is unusable (`INVALID_INPUT`) or Unity has a problem (`TECHNICAL_FAILURE`). Answer within the same or next frame; the Pi gives up after 40 ms.
3. Copy `identity` and `gesture_id` unchanged into the result. Put a random nonzero `unity_session_id` (new at every Unity start, below 2^56) into every result and into `Envelope.sender_session_id`; count `message_seq` from 1.
4. `disposition`: `APPLIED_NO_CONTACT` normally; `HIT` once per collision with a new `contact_id` (strictly increasing from 1 per session) and a nonzero `contact_tick`; `COMPLETED_MISS` when a swing ended without contact and the player should feel a miss. Set `feedback_eligible` for `HIT`/`COMPLETED_MISS` that should vibrate.
5. `serve`: `SERVE_NOT_SUPPLIED` (0) unless `serve_candidate` was set; then your decision (`SERVE_USED`, `SERVE_IRRELEVANT_PHASE`, ...). The candidate is only an observation.
6. Convert coordinates: the Pi sends right-handed, metres, +Y up, quaternion `[x, y, z, w]`. For Unity's left-handed frame mirror z: position `(x, y, -z)`, quaternion `(-x, -y, z, w)`. The grip position is **body-local** (origin between the player's shoulders, x right, y up, z backward, so forward is negative z); Unity attaches it to the avatar it moves. Use it only when `position_valid`; `depth_measured` is always false (z is a constant). Use the orientation only when `orientation_valid`; its yaw is relative to the controller's start pose.
7. `pi_status` (every 100 ms) is informational: controller/camera connection, rates and counters. No answer needed.

`tools/fake_unity.py` is a short, complete reference of these rules.

## Test plan

| Step | Setup | Check |
| --- | --- | --- |
| 1 | Real controller -> Pi, `fake_unity.py` on the laptop | Controller serial log: one response per sample (`resp` grows like `start`, `open` small, `timeout` 0), RTT; LED shows hit/miss cues with `--hit-every 2`; Pi line: `replies` = `rx ctrl`, `open` 0 |
| 2 | `fake_controller.py` -> Pi -> real Unity | `fake_controller` final line: `timeouts 0`, all `matched`; Unity receives `racket_input` at 200 Hz per controller; Pi `results ok` = `inputs sent`, `results rejected` 0 |
| 3 | One real IMU controller (plus dummy controllers) -> Pi -> Unity | Racket orientation follows the controller; Unity hit -> exactly one cue at the controller; Pi `timeouts` 0 |
| 4 | Camera (real or `fake_camera.py`) added | Pi `pos` counter grows, `position_valid` in Unity, `pi_status.camera_connected`; stop the camera: positions become invalid within 80 ms, inputs continue |

Also try: restart Unity during step 2 (pending inputs answered once with `INTERNAL_ERROR`, then normal), reboot a controller (old pending answered, new session accepted), `fake_unity.py --drop-rate 0.05` (Pi answers dropped inputs with `TIMEOUT`).

**Pass criteria:** every controller sample gets exactly one reply (no `unknown`/`duplicate` at the controller, Pi `open` returns to 0); RTT p99 at the ESP32 at most 30 ms; a cue only once per contact; no cue output later than 50 ms after the sample; all counters account for every sample (Pi `replies` = distinct samples, `dup` for repeats). The ESP32 checks its 50 ms expiry before writing the LED (`led_set`) and records `t1` afterwards, so that check alone does not prove the measured output onset is within 50 ms: measure onset (`t1 - t0`, later the motor drive) at the test.

Evidence to keep: `pi_journal.csv`, the `fake_controller` journal or the controller trace, the Pi and simulator console output, and the exact commit.

## Localhost smoke test (host, 2026-12-02)

`pi_node` (40 ms defaults) + `fake_unity.py --hit-every 2 --miss-every 3.1 --drop-rate 0.05` + `fake_controller.py --ids 1,2` (10 s, 200 Hz each) + `fake_camera.py --rate 30` on one Linux laptop, simulators run from the venv: 4000/4000 samples answered exactly once (controller: 0 timeouts, 0 late, 0 duplicate, 0 unknown, 0 invalid, 0 not canonical by the official Python Protobuf); 218 dropped Unity results became 218 Pi `TIMEOUT` replies, all received before the controller's 50 ms expiry; RTT p50 0.1 ms, p99 40.1 ms (the dropped 5 % wait for the 40 ms timeout), max 42.1 ms (localhost, not the Pi or Wi-Fi); 5 hit and 3 miss cues, each once; 2000 inputs with a camera position (controller 2 has no camera person); 0 decode errors, `open=0` at the end, status at 10 Hz. Same run plus `fake_controller.py --duplicate-rate 0.05`: 207 duplicate datagrams, counted `dup=207` by the Pi, never forwarded to Unity and never answered twice (controller: 4000/4000 matched, 0 duplicate replies, 0 timeouts).

## Pi 3 build and LAN smoke test (2026-12-10)

Raspberry Pi 3 Model B Rev 1.2, Raspberry Pi OS Lite 64-bit (Debian 13, image 2026-10-06), commit `4b9a875`, GCC 14.2, CMake 3.31: Release build with `-j2` in 1 min 47 s, `ctest` 6/6 passed. Network smoke test over wired LAN (Pi and laptop on the same /24, no Wi-Fi): `pi_node --controller 1:1:0:R --controller 2:2:0:R` on the Pi, `fake_unity.py --hit-every 2 --miss-every 3.1` and `fake_controller.py --ids 1,2 --serve-every 4` (20 s, 200 Hz each) on the laptop: 8000/8000 samples answered exactly once (0 timeouts, 0 late, 0 duplicate, 0 unknown, 0 invalid, 0 not canonical), RTT at the fake controller p50 0.99 ms, p99 1.18 ms, max 1.63 ms; Pi `results ok=8000`, `rejected=0`, `open=0`, 0 decode or send errors; 11 hit and 7 miss cues, each once; 1005 serve candidates. No camera, no real ESP32, no Wi-Fi, no real Unity; CPU load not measured.

## Known limits

- **Cue cutoff.** The Pi checks its cutoff when the result arrives and again right before sending the reply; both use the Pi clock only.
- **No clock sync.** The Pi measures its 40 ms result timeout and 40 ms cue cutoff from its own receive time; the uplink delay is not included. The ESP32's own 50 ms expiry (on its clock) is the hard guarantee that no cue is output late. The 40 ms default leaves about 10 ms for Wi-Fi up and down, so a Pi `TIMEOUT` reply normally reaches the controller before its expiry. If the measured Wi-Fi delay is larger, lower both values.
- Camera frame age is measured from Pi arrival, not from exposure.
- **Yaw is relative** to the controller's start pose and drifts (6-axis IMU, no magnetometer). The sensor mounting is not calibrated: sensor axes are taken as racket axes; the serve detector assumes the sensor x axis runs along the handle.
- **Depth is not measured**: z is a configured constant. The grip position is the wrist joint scaled by a configured shoulder width per frame (2.5D); turning the body changes the apparent shoulder width and therefore the scale.
- `linear_velocity_valid` is always false (no velocity estimate).
- The serve detector is a placeholder (racket raised above 60 degrees for 150 ms).
- After a Unity restart, inputs pending at that moment are answered `INTERNAL_ERROR` even if the new Unity answers them.
- Control commands (start/stop, calibration, association) are open; the controller-to-player mapping is a static command-line setting (`association_version` 1, `calibration_id` 1).
- Pi 3 CPU load, latency under Wi-Fi and four controllers have not been measured. The journal write (at most every 100 ms, blocking) is a test-only simplification.
