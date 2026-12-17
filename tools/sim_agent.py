#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Laptop helper for the Pi dashboard: runs the simulators on this laptop.

A browser cannot send UDP, so when the dashboard's "Simulation runs on: This
laptop" is chosen, the dashboard page asks this helper (over HTTP on
127.0.0.1) to start tools/fake_unity.py, fake_controller.py and fake_camera.py
here. They send to the Pi like real devices and take the load off the Pi.

    .venv/bin/python tools/sim_agent.py --pi 10.24.99.215

Security (it starts processes on this laptop):
- listens on 127.0.0.1 only; requests must name 127.0.0.1/localhost as Host
  (against DNS rebinding);
- every request needs the header X-Motion-Dashboard: 1, so browsers must send a
  CORS preflight first; CORS and Chrome's Private Network Access preflight are
  answered only for the dashboard origin http://<pi>:8080 (plus --allow-origin);
- only the three simulators can be started, only with validated numbers (the
  ranges of tools/pi_dashboard/control.py), never through a shell.

API: GET /status, POST /start {sim, options, ids}, POST /stop {sim | "all"}.
"""

import argparse
import collections
import ipaddress
import json
import os
import pathlib
import signal
import socket
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / "pi_dashboard"))
import control  # noqa: E402  (stdlib only: validation and argument building)

VERSION = "1"
DEFAULT_PORT = 8765
SCRIPTS = {"unity": "fake_unity.py", "controllers": "fake_controller.py", "camera": "fake_camera.py"}
ALLOWED_HEADERS = {"x-motion-dashboard", "content-type"}
MAX_BODY = 8192


# ---------------------------------------------------------------- pure helpers (unit-tested)
def parse_pi(text):
    """'10.24.99.215' or '10.24.99.215:8080' -> (host, dashboard_port)."""
    text = str(text or "").strip()
    host, _, port = text.partition(":")
    host = control.ipv4(host, "--pi")
    if port:
        if not port.isdigit() or not 1 <= int(port) <= 65535:
            raise control.ValidationError(f"--pi: bad port {port!r}")
        return host, int(port)
    return host, 8080


def dashboard_origins(host, port, extra=()):
    origins = {f"http://{host}:{port}"}
    if port == 80:
        origins.add(f"http://{host}")
    for o in extra:
        origins.add(o.rstrip("/"))
    return origins


def validate_ids(ids):
    if not isinstance(ids, list) or not ids:
        raise control.ValidationError("no controller IDs to simulate (is pi_node running?)")
    if len(ids) > control.MAX_CONTROLLERS:
        raise control.ValidationError(f"at most {control.MAX_CONTROLLERS} controllers")
    out = []
    for i in ids:
        v = control.number(i, "Controller ID", 1, 255, True)
        if v in out:
            raise control.ValidationError(f"Controller ID {v} is used twice")
        out.append(v)
    return out


def build_argv(python, sim, options, ids, pi_host):
    """Full child argv from untrusted request data (raises ValidationError)."""
    if sim not in SCRIPTS:
        raise control.ValidationError("unknown simulator")
    opts = control.validate_sim(sim, options if isinstance(options, dict) else {})
    ids = validate_ids(ids) if sim == "controllers" else None
    args = control.sim_argv(sim, opts, ids, pi_host)   # fake_unity answers the sender (the Pi)
    return [python, "-u", str(HERE / SCRIPTS[sim])] + args, opts


def cors_decision(method, headers, origins):
    """Returns (status, extra_headers) for a request; status None = go on.

    headers: dict with lower-case keys. Implements CORS for the dashboard origin
    only and Chrome's Private Network Access preflight."""
    origin = headers.get("origin")
    host = (headers.get("host") or "").rsplit(":", 1)[0]
    if host not in ("127.0.0.1", "localhost"):
        return 403, {}
    if origin is not None and origin not in origins:
        return 403, {}
    allow = {"Access-Control-Allow-Origin": origin, "Vary": "Origin"} if origin else {}
    if method == "OPTIONS":
        if origin is None:
            return 403, {}
        req_method = headers.get("access-control-request-method", "")
        req_headers = {h.strip().lower() for h in headers.get("access-control-request-headers", "").split(",")
                       if h.strip()}
        if req_method not in ("GET", "POST") or not req_headers <= ALLOWED_HEADERS:
            return 403, {}
        out = dict(allow)
        out.update({"Access-Control-Allow-Methods": "GET, POST",
                    "Access-Control-Allow-Headers": "X-Motion-Dashboard, Content-Type",
                    "Access-Control-Max-Age": "600"})
        if headers.get("access-control-request-private-network") == "true":
            out["Access-Control-Allow-Private-Network"] = "true"
        return 204, out
    if method not in ("GET", "POST"):
        return 405, allow
    if headers.get("x-motion-dashboard") != "1":
        return 403, allow
    return None, allow


def laptop_ip(pi_host):
    """Address of this laptop on the route to the Pi (UDP connect sends nothing)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect((pi_host, 41000))
        return s.getsockname()[0]
    except OSError:
        return None
    finally:
        s.close()


# ---------------------------------------------------------------- child processes
class Sim:
    def __init__(self, name):
        self.name = name
        self.proc = None
        self.argv = None
        self.options = None
        self.since = None
        self.exit = None
        self.stopping = False
        self.out = collections.deque(maxlen=40)

    def state(self):
        if self.proc is not None and self.proc.poll() is None:
            return "running"
        if self.exit not in (None, 0) and not self.stopping:
            return "failed"
        return "stopped"

    def info(self):
        return {"state": self.state(), "pid": self.proc.pid if self.proc and self.proc.poll() is None else None,
                "options": self.options, "args": self.argv[3:] if self.argv else None,
                "since_ms": int(self.since * 1000) if self.since else None, "exit_code": self.exit,
                "output": list(self.out)[-15:]}


class Agent:
    def __init__(self, pi_host, python=sys.executable):
        self.pi_host = pi_host
        self.python = python
        self.sims = {k: Sim(k) for k in SCRIPTS}
        self.lock = threading.Lock()

    def status(self):
        with self.lock:
            return {"agent": VERSION, "pi": self.pi_host, "laptop_ip": laptop_ip(self.pi_host),
                    "sims": {k: s.info() for k, s in self.sims.items()}}

    def start(self, sim, options, ids):
        argv, opts = build_argv(self.python, sim, options, ids, self.pi_host)
        with self.lock:
            s = self.sims[sim]
            self._stop(s)
            s.out.clear()
            s.out.append("$ " + " ".join(argv[2:]))
            kw = {}
            if os.name == "nt":
                kw["creationflags"] = subprocess.CREATE_NEW_PROCESS_GROUP
            else:
                kw["start_new_session"] = True   # own process group: Ctrl+C here does not hit it twice
            s.proc = subprocess.Popen(argv, cwd=str(HERE.parent), stdin=subprocess.DEVNULL,
                                      stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                      bufsize=1, **kw)
            s.argv, s.options, s.since, s.exit, s.stopping = argv, opts, time.time(), None, False
            threading.Thread(target=self._read, args=(s, s.proc), daemon=True).start()
        return {"ok": True, "pid": s.proc.pid}

    @staticmethod
    def _read(s, proc):
        for line in proc.stdout:
            s.out.append(line.rstrip("\n"))
        code = proc.wait()
        if s.proc is proc:
            s.exit = code

    def _stop(self, s):
        p = s.proc
        if p is None or p.poll() is not None:
            return
        s.stopping = True
        steps = [(signal.SIGINT, 3.0), (signal.SIGTERM, 2.0)] if os.name != "nt" else []
        for sig, wait in steps:   # SIGINT first: the simulators print their final summary
            try:
                os.killpg(p.pid, sig)
            except ProcessLookupError:
                return
            try:
                p.wait(wait)
                return
            except subprocess.TimeoutExpired:
                pass
        p.kill()
        p.wait()

    def stop(self, sim):
        if sim != "all" and sim not in SCRIPTS:
            raise control.ValidationError("unknown simulator")
        with self.lock:
            for k, s in self.sims.items():
                if sim in ("all", k):
                    self._stop(s)
        return {"ok": True}


# ---------------------------------------------------------------- HTTP
def make_handler(agent, origins):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"
        server_version = "motion-sim-agent/" + VERSION

        def log_message(self, fmt, *args):
            pass

        def _send(self, code, obj=None, extra=None):
            body = b"" if obj is None else json.dumps(obj).encode()
            self.send_response(code)
            for k, v in (extra or {}).items():
                self.send_header(k, v)
            if obj is not None:
                self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _handle(self, method):
            headers = {k.lower(): v for k, v in self.headers.items()}
            code, extra = cors_decision(method, headers, origins)
            if code is not None:
                if code >= 400:
                    self.close_connection = True
                self._send(code, None if code == 204 else {"error": "refused"}, extra)
                return
            path = self.path.split("?", 1)[0]
            try:
                if method == "GET" and path == "/status":
                    self._send(200, agent.status(), extra)
                    return
                if method != "POST" or path not in ("/start", "/stop"):
                    self._send(404, {"error": "not found"}, extra)
                    return
                length = int(self.headers.get("Content-Length") or 0)
                if length > MAX_BODY:
                    raise control.ValidationError("request too large")
                try:
                    body = json.loads(self.rfile.read(length) or b"{}")
                except ValueError:
                    raise control.ValidationError("request is not JSON") from None
                if not isinstance(body, dict):
                    raise control.ValidationError("request is not a JSON object")
                if path == "/start":
                    result = agent.start(str(body.get("sim")), body.get("options"), body.get("ids"))
                else:
                    result = agent.stop(str(body.get("sim")))
                self._send(200, result, extra)
            except control.ValidationError as error:
                self._send(400, {"error": str(error)}, extra)
            except OSError as error:
                self._send(500, {"error": str(error)}, extra)

        def do_GET(self):  # noqa: N802
            self._handle("GET")

        def do_POST(self):  # noqa: N802
            self._handle("POST")

        def do_OPTIONS(self):  # noqa: N802
            self._handle("OPTIONS")

        def do_PUT(self):  # noqa: N802
            self._handle("PUT")

        def do_DELETE(self):  # noqa: N802
            self._handle("DELETE")

    return Handler


def serve(agent, origins, port):
    server = ThreadingHTTPServer(("127.0.0.1", port), make_handler(agent, origins))
    server.daemon_threads = True
    return server


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--pi", required=True, help="Pi IP, or IP:PORT of the dashboard (default port 8080)")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT, help=f"local port (default {DEFAULT_PORT})")
    ap.add_argument("--allow-origin", action="append", default=[],
                    help="another dashboard origin allowed to use the helper, e.g. http://10.24.99.216:8080")
    args = ap.parse_args()
    try:
        host, dport = parse_pi(args.pi)
    except control.ValidationError as error:
        ap.error(str(error))
    origins = dashboard_origins(host, dport, args.allow_origin)
    agent = Agent(host)
    server = serve(agent, origins, args.port)
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt))
    print(f"sim_agent: http://127.0.0.1:{args.port}/ for {', '.join(sorted(origins))}; "
          f"simulators send to {host}, this laptop is {laptop_ip(host) or 'not routable to the Pi'}. "
          "Ctrl+C stops it and all simulators.", flush=True)
    try:
        server.serve_forever(poll_interval=0.5)
    except KeyboardInterrupt:
        pass
    finally:
        agent.stop("all")
        server.server_close()
        print("sim_agent: stopped", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
