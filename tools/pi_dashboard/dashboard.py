#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Passive live dashboard for the Pi node (integration-test diagnostics).

Captures the Pi node's UDP traffic passively (AF_PACKET, kernel timestamps,
in-kernel BPF filter), decodes it, correlates every controller transaction
across its four legs and serves a live web UI (HTTP + Server-Sent Events).

It never sends to, binds or otherwise touches the controller/camera/Unity
ports and is not part of the Pi path: pi_node runs the same with or without
it. Run it niced (the systemd unit uses Nice=10). Needs root or CAP_NET_RAW.

Usage: sudo nice -n 10 python3 tools/pi_dashboard/dashboard.py [--http-port 8080]
           [--controller-port 41000] [--camera-port 41020] [--unity-port 41050]
           [--pi-unity-port 41051]
Endpoints: /  (UI), /api/stream (SSE), /api/state, /api/history, /api/export.json,
           /api/export.csv, POST /api/reset
Control:   GET /api/control, POST /api/control/pi_node|sim|sim_remote|demo (see control.py; every
           POST needs the header X-Motion-Dashboard: 1)
"""

import argparse
import datetime
import gc
import http.server
import io
import json
import pathlib
import queue
import signal
import subprocess
import sys
import threading
import time
import traceback

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import analysis  # noqa: E402
import control as control_mod  # noqa: E402
import proto_loader  # noqa: E402
import sysinfo as sysinfo_mod  # noqa: E402

VERSION = "1.0"
TICK_S = 0.1
STATS_EVERY = 10         # stats (percentiles, histograms) every 10 ticks = 1 Hz
MAX_SSE_CLIENTS = 12


def _json(obj):
    return json.dumps(obj, separators=(",", ":"), default=str).encode()


def mono_to_real_ns():
    best = None
    for _ in range(3):
        a = time.time_ns()
        m = time.monotonic_ns()
        b = time.time_ns()
        if best is None or b - a < best[0]:
            best = (b - a, (a + b) // 2 - m)
    return best[1]


class Hub:
    """Latest tick payload for SSE clients (single producer, many readers)."""

    def __init__(self):
        self.cond = threading.Condition()
        self.seq = 0
        self.payload = b"{}"
        self.clients = 0

    def publish(self, payload):
        with self.cond:
            self.payload = payload
            self.seq += 1
            self.cond.notify_all()


class Engine:
    """Owns the analyzer; everything stateful runs on the capture thread."""

    def __init__(self, args, v3, v4):
        self.args = args
        self.ports = analysis.Ports(args.controller_port, args.camera_port, args.unity_port,
                                    args.pi_unity_port)
        self.an = analysis.Analyzer(v3, v4, self.ports)
        self.an.reset_all(time.time_ns())
        self.hub = Hub()
        self.requests = queue.Queue(maxsize=32)
        self.sys = sysinfo_mod.SysInfo(self.ports.as_dict())
        self.capture = None
        self.capture_error = None
        self.last_state = b"{}"
        self.started = time.time()
        self.sys.capture_stats = self._capture_stats
        self.last_devices = None
        self.control = control_mod.Control(sysinfo=lambda: self.sys.info,
                                           devices=lambda: self.last_devices)

    def _capture_stats(self):
        if self.capture is None:
            return {"error": self.capture_error or "not started"}
        return self.capture.stats()

    # Requests from HTTP threads, executed on the capture thread.
    def call(self, fn, timeout=5.0):
        box = {}
        done = threading.Event()
        try:
            self.requests.put_nowait((fn, box, done))
        except queue.Full:
            raise RuntimeError("busy")
        if not done.wait(timeout):
            raise RuntimeError("capture thread did not answer")
        if "error" in box:
            raise RuntimeError(box["error"])
        return box["result"]

    def _serve_requests(self):
        while True:
            try:
                fn, box, done = self.requests.get_nowait()
            except queue.Empty:
                return
            try:
                box["result"] = fn()
            except Exception as error:  # noqa: BLE001
                box["error"] = f"{error}"
                traceback.print_exc()
            done.set()

    def config(self):
        node = self.sys.info.get("pi_node") or {}
        cfg = node.get("config") or {}
        return {"ports": self.ports.as_dict(),
                "pi_timeout_ms": cfg.get("result_timeout_ms", analysis.PI_TIMEOUT_MS),
                "cue_cutoff_ms": cfg.get("cue_cutoff_ms", analysis.PI_TIMEOUT_MS),
                "esp_expiry_ms": analysis.ESP32_EXPIRY_MS,
                "controller_hz": analysis.CONTROLLER_HZ, "status_hz": analysis.STATUS_HZ,
                "camera_hz": analysis.CAMERA_HZ, "connected_s": analysis.CONNECTED_S,
                "window_s": analysis.WINDOW_S, "version": VERSION,
                "hist_per_decade": analysis.HIST_PER_DECADE,
                "hist_log_min": analysis.HIST_LOG_MIN}

    def expected(self):
        node = self.sys.info.get("pi_node") or {}
        if not node.get("running"):
            return {}
        return (node.get("config") or {}).get("controllers") or {}

    def build_tick(self, tick_no):
        an = self.an
        now_ns = time.time_ns()
        an.mono_to_real_ns = mono_to_real_ns()
        an.tick(now_ns)
        events, tail = an.take_events()
        info = self.sys.info
        devices = an.devices(now_ns, self.expected())
        self.last_devices = devices
        out = {"type": "tick", "t": now_ns // 1_000_000, "tick": tick_no,
               "devices": devices, "rates": an.rates,
               "alerts": an.alerts(now_ns, devices, info),
               "counts": an.counts(), "icmp": list(an.icmp)[-5:],
               "events": events, "tail": tail, "config": self.config(),
               "since_ms": an.reset_ns // 1_000_000, "started_ms": int(self.started * 1000),
               "control": self.control.summary()}
        if tick_no % STATS_EVERY == 0:
            out["stats"] = an.stats(now_ns)
            out["sys"] = info            # host info changes at 1 Hz
        return out

    def capture_loop(self):
        import capture as capture_mod
        all_ports = (self.ports.controller, self.ports.camera, self.ports.unity,
                     self.ports.pi_unity)
        while True:
            try:
                self.capture = capture_mod.Capture(all_ports)
                self.capture_error = None
                print(f"dashboard: capturing UDP ports {sorted(all_ports)} on all interfaces",
                      flush=True)
            except OSError as error:
                self.capture = None
                self.capture_error = f"{error} (needs root/CAP_NET_RAW)"
                print(f"dashboard: capture unavailable: {self.capture_error}", flush=True)
            try:
                self._loop()
            except Exception:  # noqa: BLE001 - keep the dashboard alive
                traceback.print_exc()
                time.sleep(1.0)
            if self.capture is not None:
                self.capture.close()
                self.capture = None

    def _loop(self):
        if self.args.profile_s > 0 and self.capture is not None:
            import cProfile
            import pstats
            prof = cProfile.Profile()
            prof.enable()
            try:
                self._loop_inner(time.monotonic() + self.args.profile_s)
            finally:
                prof.disable()
                self.args.profile_s = 0
                out = io.StringIO()
                pstats.Stats(prof, stream=out).sort_stats("tottime").print_stats(30)
                print(out.getvalue(), flush=True)
        self._loop_inner(None)

    def _loop_inner(self, until):
        an = self.an
        cap = self.capture
        next_tick = time.monotonic() + TICK_S
        tick_no = 0
        on_udp = an.handle
        on_icmp = an.handle_icmp
        while True:
            if cap is not None:
                cap.poll(on_udp, on_icmp)
            else:
                time.sleep(TICK_S)
                if tick_no >= 50:
                    return              # retry opening the capture every ~5 s
            now = time.monotonic()
            if until is not None and now >= until:
                return
            if now >= next_tick:
                next_tick += TICK_S
                if next_tick < now:
                    next_tick = now + TICK_S
                tick_no += 1
                self._serve_requests()
                if self.hub.clients == 0 and tick_no % STATS_EVERY != 0:
                    # Nobody watching: keep the analysis current (eviction,
                    # rates, buckets) but skip building/encoding the UI tick.
                    self.an.mono_to_real_ns = mono_to_real_ns()
                    self.an.tick(time.time_ns())
                    self.an.take_events()
                    continue
                state = self.build_tick(tick_no)
                payload = _json(state)
                if "stats" in state:
                    self.last_state = payload
                self.hub.publish(payload)

    # --- request bodies (capture thread)
    def history(self):
        return _json({"type": "history", "series": self.an.series(),
                      "config": self.config()})

    def reset(self):
        self.an.reset_stats(time.time_ns())
        return {"ok": True}

    def export(self):
        an = self.an
        now_ns = time.time_ns()
        devices = an.devices(now_ns, self.expected())
        self.last_devices = devices
        stats = an.stats(now_ns)
        return {
            "meta": {"tool": "motion-tennis pi_dashboard", "version": VERSION,
                     "generated": datetime.datetime.now().astimezone().isoformat(),
                     "since": datetime.datetime.fromtimestamp(
                         an.reset_ns / 1e9).astimezone().isoformat(),
                     "dashboard_started": datetime.datetime.fromtimestamp(
                         self.started).astimezone().isoformat(),
                     "clock": "kernel capture timestamps (CLOCK_REALTIME) on the Pi",
                     "note": "passive capture; owd values are relative (no clock sync)"},
            "config": self.config(), "sys": self.sys.info, "devices": devices,
            "alerts": an.alerts(now_ns, devices, self.sys.info), "rates": an.rates,
            "link": stats["link"], "camera": stats["camera"], **an.export(now_ns),
        }


def export_csv(data):
    buf = io.StringIO()
    buf.write("section,scope,metric,window,n,min,p50,p95,p99,max,mean,over_pi_timeout,"
              "over_esp_expiry\n")
    cols = ("n", "min", "p50", "p95", "p99", "max", "mean", "over_pi", "over_esp")

    def row(section, scope, metric, summary):
        for window in ("recent", "all"):
            s = summary.get(window) or {}
            vals = ["" if s.get(c) is None else str(s.get(c)) for c in cols]
            buf.write(f"{section},{scope},{metric},{window}," + ",".join(vals) + "\n")

    for scope, legs in data["legs"].items():
        for metric, summary in legs.items():
            row("latency_ms" if scope != "camera" else "camera_ms", scope, metric, summary)
    for scope, legs in data["detail"].items():
        for metric, summary in legs.items():
            row("pi_detail_ms", scope, metric, summary)
    buf.write("\nsection,key,value\n")

    def flat(prefix, obj):
        if isinstance(obj, dict):
            for k, v in obj.items():
                flat(f"{prefix}.{k}" if prefix else str(k), v)
        elif isinstance(obj, (list, tuple)):
            buf.write(f"count,{prefix},\"{json.dumps(obj)}\"\n".replace('""', '"'))
        else:
            buf.write(f"count,{prefix},{obj}\n")

    flat("", data["counts"])
    for cid, link in data["link"].items():
        for k in ("jitter_sd_ms", "drift_ppm", "lost", "dups", "reordered", "restarts",
                  "loss_pct"):
            buf.write(f"link,controller_{cid}.{k},{link.get(k)}\n")
    for d in data["devices"]["controllers"]:
        buf.write(f"device,controller_{d['id']}.state,{d['state']}\n")
        buf.write(f"device,controller_{d['id']}.endpoint,{d.get('ip')}:{d.get('port')}\n")
    u = data["devices"]["unity"]
    buf.write(f"device,unity.state,{u['state']}\ndevice,unity.endpoint,{u['ip']}:{u['port']}\n")
    buf.write(f"device,camera.state,{data['devices']['camera']['state']}\n")
    status = data["devices"]["pi"].get("status") or {}
    for k, v in (status.get("counters") or {}).items():
        buf.write(f"pi_status,{k},{v}\n")
    return buf.getvalue()


def make_handler(engine):
    index_path = HERE / "static" / "index.html"

    class Handler(http.server.BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"
        server_version = "pi-dashboard/" + VERSION

        def log_message(self, fmt, *args):  # quiet: only errors are printed
            pass

        def _send(self, code, body, ctype="application/json", extra=None):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            for k, v in (extra or {}).items():
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):  # noqa: N802
            path = self.path.split("?", 1)[0]
            try:
                if path in ("/", "/index.html"):
                    self._send(200, index_path.read_bytes(), "text/html; charset=utf-8")
                elif path == "/api/stream":
                    self._stream()
                elif path == "/api/state":
                    self._send(200, engine.last_state)
                elif path == "/api/history":
                    self._send(200, engine.call(engine.history))
                elif path == "/api/export.json":
                    stamp = time.strftime("%Y%m%d-%H%M%S")
                    body = json.dumps(engine.call(engine.export), indent=1,
                                      default=str).encode()
                    self._send(200, body, extra={
                        "Content-Disposition": f'attachment; filename="pi-dashboard-{stamp}.json"'})
                elif path == "/api/export.csv":
                    stamp = time.strftime("%Y%m%d-%H%M%S")
                    body = export_csv(engine.call(engine.export)).encode()
                    self._send(200, body, "text/csv; charset=utf-8", extra={
                        "Content-Disposition": f'attachment; filename="pi-dashboard-{stamp}.csv"'})
                elif path == "/api/control":
                    self._send(200, _json(engine.control.details()))
                elif path == "/api/health":
                    self._send(200, _json({"ok": True, "capture": engine._capture_stats()}))
                elif path == "/favicon.ico":
                    self._send(204, b"", "image/x-icon")
                else:
                    self._send(404, b'{"error":"not found"}')
            except (BrokenPipeError, ConnectionResetError):
                pass
            except RuntimeError as error:
                self._send(503, _json({"error": str(error)}))

        def _body(self):
            length = int(self.headers.get("Content-Length") or 0)
            if length > 16384:
                raise control_mod.ValidationError("request too large")
            raw = self.rfile.read(length) if length else b""
            if not raw:
                return {}
            try:
                body = json.loads(raw)
            except ValueError:
                raise control_mod.ValidationError("request is not JSON") from None
            if not isinstance(body, dict):
                raise control_mod.ValidationError("request is not a JSON object")
            return body

        def _csrf_ok(self):
            # A custom header cannot be sent cross-site without a CORS preflight, which
            # this server never allows; a foreign Origin is refused as well.
            if self.headers.get("X-Motion-Dashboard") != "1":
                return False
            origin = self.headers.get("Origin")
            return origin is None or origin.split("://", 1)[-1] == self.headers.get("Host")

        def do_POST(self):  # noqa: N802
            path = self.path.split("?", 1)[0]
            try:
                if not self._csrf_ok():
                    self.close_connection = True
                    self._send(403, _json({"error": "refused: control requests need the dashboard page (header X-Motion-Dashboard, same origin)"}))
                    return
                body = self._body()
                ctl = engine.control
                if path == "/api/reset":
                    result = engine.call(engine.reset)
                elif path == "/api/control/pi_node":
                    result = ctl.pi_node(str(body.get("action")), body.get("config"),
                                         bool(body.get("confirm")))
                elif path == "/api/control/sim":
                    result = ctl.sim(str(body.get("sim")), str(body.get("action")),
                                     body.get("options"))
                elif path == "/api/control/sim_remote":
                    result = ctl.set_remote(bool(body.get("active")), body.get("laptop_ip"),
                                            body.get("sims"))
                elif path == "/api/control/demo":
                    action = body.get("action")
                    if action == "start":
                        result = ctl.run_demo(bool(body.get("force")), body.get("options"),
                                              body.get("laptop_ip"))
                    elif action == "stop":
                        result = ctl.stop_demo()
                    else:
                        raise control_mod.ValidationError("unknown action")
                else:
                    self._send(404, b'{"error":"not found"}')
                    return
                self._send(200, _json(result))
            except control_mod.ValidationError as error:
                self._send(400, _json({"error": str(error)}))
            except control_mod.ControlError as error:
                self._send(error.status, _json({"error": str(error), **error.extra}))
            except subprocess.TimeoutExpired:
                self._send(504, _json({"error": "systemctl did not answer in time"}))
            except (BrokenPipeError, ConnectionResetError):
                pass
            except RuntimeError as error:
                self._send(503, _json({"error": str(error)}))

        def _stream(self):
            hub = engine.hub
            with hub.cond:
                if hub.clients >= MAX_SSE_CLIENTS:
                    self._send(503, b'{"error":"too many clients"}')
                    return
                hub.clients += 1
            try:
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Connection", "keep-alive")
                self.send_header("X-Accel-Buffering", "no")
                self.end_headers()
                self.close_connection = True
                self.wfile.write(b"retry: 1500\n\n")
                self.wfile.flush()
                last = hub.seq
                while True:
                    with hub.cond:
                        hub.cond.wait_for(lambda: hub.seq != last, timeout=10.0)
                        changed = hub.seq != last
                        last = hub.seq
                        payload = hub.payload
                    if changed:
                        self.wfile.write(b"data: " + payload + b"\n\n")
                    else:
                        self.wfile.write(b": keepalive\n\n")
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            finally:
                with hub.cond:
                    hub.clients -= 1

    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--http-host", default="0.0.0.0")
    parser.add_argument("--http-port", type=int, default=8080)
    parser.add_argument("--controller-port", type=int, default=41000)
    parser.add_argument("--camera-port", type=int, default=41020)
    parser.add_argument("--unity-port", type=int, default=41050)
    parser.add_argument("--pi-unity-port", type=int, default=41051)
    parser.add_argument("--profile-s", type=float, default=0.0,
                        help="diagnostics: profile the capture thread for S seconds, print to stdout")
    args = parser.parse_args()

    v3, v4 = proto_loader.load()
    engine = Engine(args, v3, v4)
    # Per-packet work allocates many short-lived objects without cycles: move
    # the startup heap out of the cyclic GC and run it less often.
    gc.collect()
    gc.freeze()
    gc.set_threshold(50_000, 50, 100)
    engine.sys.update()
    engine.sys.start()
    threading.Thread(target=engine.control.loop, args=(lambda: engine.hub.clients > 0,),
                     name="control", daemon=True).start()
    threading.Thread(target=engine.capture_loop, name="capture", daemon=True).start()

    server = http.server.ThreadingHTTPServer((args.http_host, args.http_port),
                                             make_handler(engine))
    server.daemon_threads = True
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt))
    print(f"dashboard: http://{engine.sys.info.get('primary_ip') or args.http_host}:"
          f"{args.http_port}/ (passive, receive-only capture)", flush=True)
    try:
        server.serve_forever(poll_interval=0.5)
    except KeyboardInterrupt:
        pass
    server.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
