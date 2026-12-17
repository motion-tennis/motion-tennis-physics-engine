# Pi dashboard (passive traffic monitor)

A live web UI on the Pi for setting up and running the [integration test](../../docs/integration-test.md): which devices are connected, what is being sent, and how long each leg of a controller transaction takes. It is a **diagnostic tool outside the Pi path**: it only captures packets passively, never sends to or binds the controller, camera or Unity ports, and `pi_node` behaves the same with or without it. The one active part is optional **process control**: buttons that start, stop and restart `pi_node` and the simulators as systemd services (see below); it never changes what `pi_node` does.

Open `http://<pi-ip>:8080/` in a browser on the same network (no internet needed; one self-contained page).

## What it shows

The page has five tabs (the selected tab is kept in the URL hash, e.g. `#timing`, and in the browser's local storage). Every metric has an "i" button with a plain-language explanation; percentiles are labelled "typical (p50)", "95 of 100 faster (p95)", "99 of 100 faster (p99)" and "slowest (max)". Latency colours follow one rule everywhere: green below 75 % of the Pi timeout, amber up to it, red above; every colour comes with an icon or text (✓ ! ✕ ▲) for colour-blind readers. The page uses a light theme; **System > Theme** switches to dark (kept in the browser).

- **Overview** (fits one 1280x800 screen): a traffic light with one status sentence and buttons for the next step (pi_node stopped: **Start**, **Run demo** when nothing is connected, **Settings**; running: **Restart**, **Stop**; during a simulation: **Stop demo**), the checklist as short sentences with a "what to do" hint (pi_node not running, controller silent/stopped/slow/not configured, Unity not answering incl. ICMP "port unreachable", replies too late, out-of-order samples, camera optional, capture drops), the live flow graph and four headline numbers (round trip at the Pi, Unity round trip, share answered within the Pi timeout, timeouts per second). The flow graph has two effect modes: **Calm** (default: few dots, event text in a fixed slot under each device) and **Show-off** (dense particles, bursts, glow); the animation pauses while another tab is open.
- **Timing**: a collapsible "How to read these numbers" explainer; the round trip at the Pi against the Pi timeout (from the pi_node command line) and the 50 ms ESP32 expiry; where the time goes: Pi in (controller_input -> racket_input), Unity round trip (racket_input -> input_result), Pi out (input_result -> feedback_result); inside the Pi (1 in 4 transactions: network card -> pi_node, fusion, pi_node -> network card, result -> reply, reply -> network card, from pi_node's own `capture_pi_us`/`fusion_pi_us`/`sent_time_us` mapped from CLOCK_MONOTONIC to the capture clock on the same host); a per-controller summary; the full table incl. Wi-Fi gap and relative delay per controller; histograms and a 2-minute series. Legs are per transaction `(controller_id, boot session, request_seq)` from kernel capture timestamps; values are exact over the last 10 s, and since reset from a 40-bins-per-decade histogram.
- **Devices & links**: a card per controller (rates, gap between samples and jitter at the Pi, relative one-way delay variation and clock drift, lost, out of order, duplicates, reboots, content), Unity (session, restarts, lost results, `unity_tick` rate) and camera (frame rate, gaps, relative delay, processing time); outcomes, Unity decisions and cues; the `pi_node` console-line format and accounting of every captured datagram; decoded `pi_status` with the capture vs. `pi_status` reconciliation; the backend's raw checks and recent ICMP errors. One-way delay is relative (no clock sync: offset minus the drift-corrected minimum).
- **Messages**: live tail of decoded messages (sampled: a few full transactions per second plus every hit, miss, timeout and error), filterable and pausable; message catalog.
- **Setup**: **Pi program** (Unity laptop IP, prefilled with the last Unity seen answering, or 127.0.0.1 for the Unity simulator; controller rows ID / player slot / camera person / hand; Advanced: Pi timeout, cue cutoff, shoulder width, grip forward; Start / Restart / Stop with the state and the last 30 console lines), **Simulation** (Run demo / Stop demo and each simulator with its options), which IP and port each device must use, how to start pi_node, Unity (or `fake_unity.py`), controllers and camera, Pi interfaces, pi_node process and command line.
- The header shows the overall status, whether pi_node runs and the stream connection; **System** (dashboard CPU, load, temperature, packets/s, capture drops, sessions) and **Menu** (export `/api/export.json`, `/api/export.csv`; reset via POST `/api/reset`) are small pop-ups.

## Start and stop from the dashboard

Install or update everything on the Pi with one idempotent script (venvs, units, permission rule, dashboard restart and a check):

```sh
cd ~/motion-tennis-physics-engine && tools/pi_dashboard/install_on_pi.sh
```

- `pi-node.service` runs `pi_node_service.sh`: `./build/pi_node $PI_NODE_ARGS --journal ~/evidence/<stamp>-pi_journal.csv`, output to the journal (`journalctl -u pi-node`) and to `~/evidence/<stamp>-console.log` (commit, addresses, arguments first), like a manual run. `PI_NODE_ARGS` is in `~/.config/motion/pi_node.env`, written by the dashboard; the form is kept in `pi_node.json`. Stop sends SIGINT (like Ctrl+C), so open samples still get their TIMEOUT reply and the final line is printed. **Not enabled at boot.**
- `motion-sim@fake_unity|fake_controller|fake_camera.service` run `tools/fake_*.py` from `~/sim-venv` (Nice=5) with `SIM_ARGS` from `~/.config/motion/sim-<name>.env`. All simulators talk to 127.0.0.1. The Unity simulator binds UDP 41050, so the dashboard allows it only while `pi_node` sends to 127.0.0.1; the controller simulator binds 41001 and simulates the controller IDs `pi_node` expects, minus real controllers that are connected.
- **Run demo** starts `pi_node` with `--unity-host 127.0.0.1` and the saved controllers (if it is not running; a running real test is replaced only after a confirmation, never while real controllers are connected), then the three simulators. **Stop demo** stops the simulators, and `pi_node` only if the demo started it. While a simulator runs, the header shows SIMULATION, devices from 127.0.0.1 are marked "(sim)", and real devices seen at the same time raise a warning.
- Permissions: the dashboard runs as `user` with `NoNewPrivileges=yes`, which blocks `sudo`. Instead the polkit rule `motion-dashboard.rules` (installed as `/etc/polkit-1/rules.d/50-motion-dashboard.rules`) lets exactly user `user` start, stop and restart exactly these four units; nothing else.
- Safety: every argument comes from validated fields (IPv4 address, whole numbers in range, R/L, no duplicate IDs, at most 4 controllers) and is written as checked tokens; nothing runs through a shell. Control requests are POST only and need the header `X-Motion-Dashboard: 1` from the same origin (blocks cross-site requests). Stop and Restart ask for confirmation while real controllers are connected. A `pi_node` that exits right after the start (for example a port in use) is reported with its last console line.
- Endpoints: `GET /api/control` (state, saved settings, console), `POST /api/control/pi_node` `{action: start|stop|restart, config, confirm}`, `POST /api/control/sim` `{sim: unity|controllers|camera, action: start|stop, options}`, `POST /api/control/demo` `{action: start|stop, force, options}`.

### Simulation on the laptop

A browser cannot send UDP. To run the simulators on the laptop instead of the Pi, start the helper on the laptop first and then choose **Simulation runs on: This laptop** in the Setup tab:

```bash
.venv/bin/python tools/sim_agent.py --pi <pi-ip>
```

The helper listens on 127.0.0.1:8765 only and answers CORS and Chrome's Private Network Access preflight only for `http://<pi-ip>:8080`. It starts only `fake_unity.py`, `fake_controller.py` and `fake_camera.py`, with the validated options from `control.py`. Tests: `.venv/bin/python -m unittest tools/test_sim_agent.py`.

## How it works

`capture.py`: AF_PACKET/ETH_P_ALL socket on all interfaces (incl. loopback) with a TPACKET_V3 receive ring and an in-kernel BPF filter (IPv4 UDP with port 41000/41020/41050/41051 as source or destination, ICMP unreachable; the loopback transmit copy is dropped so nothing is counted twice). Timestamps are the kernel's (receive at the driver, transmit at the tap). `analysis.py`: Protobuf decode (generated code), correlation table bounded to 20000 open transactions with 2 s eviction (counted), O(1) per packet, percentiles only at 1 Hz. `dashboard.py`: one process, a capture thread that owns all state, HTTP + Server-Sent Events on port 8080 (10 Hz ticks, 1 Hz statistics).

## Run

```sh
# Pi, once: venv with the Protobuf runtime
python3 -m venv ~/dash-venv && ~/dash-venv/bin/pip install -r tools/pi_dashboard/requirements.txt
# generated code: copy tools/pi_dashboard/generated from a machine with grpcio-tools
#   (python tools/pi_dashboard/proto_loader.py), or install grpcio-tools on the Pi
# service (runs as user `user` with CAP_NET_RAW only, Nice=10, restarts on failure)
sudo cp tools/pi_dashboard/motion-dashboard.service /etc/systemd/system/
sudo systemctl daemon-reload && sudo systemctl enable --now motion-dashboard
journalctl -u motion-dashboard -f
# manual alternative
sudo nice -n 10 ~/dash-venv/bin/python tools/pi_dashboard/dashboard.py [--http-port 8080]
```

Other ports: `--controller-port`, `--camera-port`, `--unity-port`, `--pi-unity-port` (the checklist warns if pi_node uses different ones). Unit checks: `python tools/pi_dashboard/test_analysis.py` and `python tools/pi_dashboard/test_control.py` (validation, argument building, start/stop rules with a fake systemctl).

## Limits

- CPU on the Pi 3 at 2 controllers x 200 Hz + camera 30 Hz: about 25-35 % of one core (of four), niced. Every datagram is decoded in Python.
- The Pi's legs only: Wi-Fi uplink/downlink to the ESP32 are not visible; the one-way delay is relative (no clock sync).
- Timestamps are CLOCK_REALTIME; a clock step (NTP) during a transaction distorts that one value.
- Pi-internal detail legs depend on pi_node's monotonic stamps and are sampled 1 in 4.
- The tail and the animation are sampled; counters and timing are not.
- **No authentication** (FH LAN): anyone who can reach port 8080 can read everything, reset the statistics, and **start or stop pi_node and the simulators**. The header check only stops other web pages from doing it through a visitor's browser. Use it on the test network only; to disable process control, remove the polkit rule (`sudo rm /etc/polkit-1/rules.d/50-motion-dashboard.rules`).
