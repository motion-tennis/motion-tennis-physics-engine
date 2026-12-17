# SPDX-License-Identifier: MIT
"""Start/stop pi_node and the simulators from the dashboard (systemd units).

The packet capture stays passive; this module only manages processes:
- pi_node runs as the systemd unit pi-node.service (not enabled at boot). The
  dashboard writes its arguments to ~/.config/motion/pi_node.env as
  PI_NODE_ARGS and starts/stops the unit with `systemctl` (authorized for
  exactly these units by the polkit rule motion-dashboard.rules).
- The simulators run as motion-sim@fake_unity / fake_controller / fake_camera
  with SIM_ARGS from ~/.config/motion/sim-<name>.env.

Every argument is built here from validated fields only (numbers, IPv4
addresses, R/L). Nothing is passed through a shell: subprocesses get an argv
list, and env-file tokens are checked against a strict character set.
"""

import ipaddress
import json
import os
import pathlib
import re
import signal
import subprocess
import threading
import time

PI_UNIT = "pi-node.service"
SIMS = {  # key -> (unit, human name)
    "unity": ("motion-sim@fake_unity.service", "Unity simulator"),
    "controllers": ("motion-sim@fake_controller.service", "controller simulator"),
    "camera": ("motion-sim@fake_camera.service", "camera simulator"),
}
SIM_ENV = {"unity": "sim-fake_unity.env", "controllers": "sim-fake_controller.env",
           "camera": "sim-fake_camera.env"}
LOOPBACK = "127.0.0.1"
MAX_CONTROLLERS = 4          # pi_node: kMaxControllers
REMOTE_TTL_S = 6.0           # laptop simulators reported by the page expire after this
TOKEN = re.compile(r"^[A-Za-z0-9.:,_-]+$")
DEFAULT_PI = {
    "unity_host": "",
    "controllers": [{"id": 1, "slot": 1, "person": 1, "hand": "R"},
                    {"id": 2, "slot": 2, "person": 0, "hand": "R"}],
    "result_timeout_ms": 40.0, "cue_cutoff_ms": 40.0,
    "shoulder_width_m": 0.40, "grip_forward_m": 0.35,
}
DEFAULT_SIM = {
    "unity": {"hit_every_s": 2.0, "miss_every_s": 3.1, "drop_rate": 0.0},
    "controllers": {"rate_hz": 200.0, "serve_every_s": 4.0, "duration_s": 0.0},
    "camera": {"rate_hz": 30.0},
}


class ValidationError(ValueError):
    """User input that cannot be used; the message is shown in the UI."""


class ControlError(RuntimeError):
    """A start/stop that did not work; `extra` goes to the JSON answer."""

    def __init__(self, message, status=500, **extra):
        super().__init__(message)
        self.status = status
        self.extra = extra


# ----------------------------------------------------------------- validation
def ipv4(value, field="IP address"):
    text = str(value or "").strip()
    if not text:
        raise ValidationError(f"{field} is empty")
    try:
        addr = ipaddress.IPv4Address(text)  # rejects leading zeros and junk
    except ValueError:
        raise ValidationError(f"{field}: '{text[:40]}' is not a valid IPv4 address "
                              "(like 10.24.99.20)") from None
    if addr.is_multicast or addr.is_unspecified or str(addr) == "255.255.255.255":
        raise ValidationError(f"{field}: {addr} cannot be used")
    return str(addr)


def number(value, field, lo, hi, integer=False):
    try:
        if isinstance(value, bool):
            raise ValueError
        x = float(value)
    except (TypeError, ValueError):
        raise ValidationError(f"{field} must be a number") from None
    if x != x or not lo <= x <= hi:
        raise ValidationError(f"{field} must be between {lo:g} and {hi:g}")
    if integer:
        if x != int(x):
            raise ValidationError(f"{field} must be a whole number")
        return int(x)
    return round(x, 3)


def validate_pi_node(cfg):
    """Returns a normalized pi_node configuration or raises ValidationError."""
    if not isinstance(cfg, dict):
        raise ValidationError("configuration missing")
    out = {"unity_host": ipv4(cfg.get("unity_host"), "Unity laptop IP")}
    rows = cfg.get("controllers")
    if not isinstance(rows, list) or not rows:
        raise ValidationError("add at least one controller")
    if len(rows) > MAX_CONTROLLERS:
        raise ValidationError(f"pi_node supports at most {MAX_CONTROLLERS} controllers")
    ctrls, ids = [], set()
    for n, row in enumerate(rows, 1):
        if not isinstance(row, dict):
            raise ValidationError(f"controller row {n} is invalid")
        cid = number(row.get("id"), f"Controller row {n}: ID", 1, 255, True)
        if cid in ids:
            raise ValidationError(f"Controller ID {cid} is used twice")
        ids.add(cid)
        hand = str(row.get("hand", "R")).strip().upper()
        if hand not in ("R", "L"):
            raise ValidationError(f"Controller {cid}: hand must be R or L")
        ctrls.append({"id": cid,
                      "slot": number(row.get("slot"), f"Controller {cid}: player slot", 1, 4, True),
                      "person": number(row.get("person", 0), f"Controller {cid}: camera person",
                                       0, 16, True),
                      "hand": hand})
    out["controllers"] = ctrls
    out["result_timeout_ms"] = number(cfg.get("result_timeout_ms", 40), "Pi timeout (ms)", 1, 1000)
    out["cue_cutoff_ms"] = number(cfg.get("cue_cutoff_ms", 40), "Cue cutoff (ms)", 0, 1000)
    out["shoulder_width_m"] = number(cfg.get("shoulder_width_m", 0.40), "Shoulder width (m)",
                                     0.1, 1.0)
    out["grip_forward_m"] = number(cfg.get("grip_forward_m", 0.35), "Grip forward (m)", 0.0, 1.5)
    return out


def _fmt(x):
    return f"{x:g}"


def pi_node_argv(cfg):
    """pi_node arguments (without --journal, the unit adds it) from a validated config."""
    argv = ["--unity-host", cfg["unity_host"]]
    for c in cfg["controllers"]:
        argv += ["--controller", f"{c['id']}:{c['slot']}:{c['person']}:{c['hand']}"]
    argv += ["--result-timeout-ms", _fmt(cfg["result_timeout_ms"]),
             "--cue-cutoff-ms", _fmt(cfg["cue_cutoff_ms"]),
             "--shoulder-width-m", _fmt(cfg["shoulder_width_m"]),
             "--grip-forward-m", _fmt(cfg["grip_forward_m"])]
    return argv


def validate_sim(kind, opts):
    if kind not in SIMS:
        raise ValidationError("unknown simulator")
    opts = opts if isinstance(opts, dict) else {}
    d = DEFAULT_SIM[kind]
    if kind == "unity":
        return {"hit_every_s": number(opts.get("hit_every_s", d["hit_every_s"]),
                                      "Hit every (s)", 0, 600),
                "miss_every_s": number(opts.get("miss_every_s", d["miss_every_s"]),
                                       "Miss every (s)", 0, 600),
                "drop_rate": number(opts.get("drop_rate", d["drop_rate"]),
                                    "Drop rate", 0, 0.9)}
    if kind == "controllers":
        return {"rate_hz": number(opts.get("rate_hz", d["rate_hz"]), "Rate (Hz)", 1, 400),
                "serve_every_s": number(opts.get("serve_every_s", d["serve_every_s"]),
                                        "Serve every (s)", 0, 600),
                "duration_s": number(opts.get("duration_s", d["duration_s"]),
                                     "Duration (s)", 0, 86400)}
    return {"rate_hz": number(opts.get("rate_hz", d["rate_hz"]), "Camera rate (frames/s)", 30, 60)}


def sim_argv(kind, opts, ids=None, pi_host=LOOPBACK):
    """Simulator arguments from validated options. On the Pi the simulators talk to
    127.0.0.1; tools/sim_agent.py passes the Pi's address to run them on a laptop."""
    if kind == "unity":
        return ["--hit-every", _fmt(opts["hit_every_s"]), "--miss-every", _fmt(opts["miss_every_s"]),
                "--drop-rate", _fmt(opts["drop_rate"]), "--quiet"]
    if kind == "controllers":
        if not ids:
            raise ValidationError("no controller IDs to simulate")
        return ["--pi-host", pi_host, "--ids", ",".join(str(int(i)) for i in ids),
                "--rate", _fmt(opts["rate_hz"]), "--serve-every", _fmt(opts["serve_every_s"]),
                "--duration-s", _fmt(opts["duration_s"]), "--quiet"]
    return ["--pi-host", pi_host, "--rate", _fmt(opts["rate_hz"])]


def env_file_text(name, argv):
    """KEY="tok tok" for a systemd EnvironmentFile; every token is checked."""
    if not re.match(r"^[A-Z_]+$", name):
        raise ValueError("bad variable name")
    for tok in argv:
        if not TOKEN.match(tok):
            raise ValidationError(f"unsafe value: {tok[:40]!r}")
    return f'{name}="{" ".join(argv)}"\n'


# ----------------------------------------------------------------- controller
class Control:
    """Process control. Thread-safe; status is refreshed by a background thread."""

    def __init__(self, config_dir=None, runner=None, sysinfo=None, devices=None):
        self.dir = pathlib.Path(config_dir or pathlib.Path.home() / ".config" / "motion")
        self.run = runner or self._run
        self.sysinfo = sysinfo or (lambda: {})      # -> engine.sys.info
        self.devices = devices or (lambda: None)    # -> current device list (or None)
        self.lock = threading.Lock()
        self.op_lock = threading.Lock()
        self.units = {}
        self.updated = 0.0
        self.available = None
        self.last_error = None
        self._demo = self._read_json("demo.json", {"active": False})
        self._remote = {"active": False}

    # --- helpers
    @staticmethod
    def _run(argv, timeout=10.0):
        res = subprocess.run(argv, capture_output=True, text=True, timeout=timeout, check=False)
        return res.returncode, res.stdout, res.stderr

    def _read_json(self, name, default):
        try:
            return json.loads((self.dir / name).read_text())
        except (OSError, ValueError):
            return default

    def _write(self, name, text):
        self.dir.mkdir(parents=True, exist_ok=True)
        tmp = self.dir / (name + ".tmp")
        tmp.write_text(text)
        os.replace(tmp, self.dir / name)

    def saved_pi(self):
        cfg = self._read_json("pi_node.json", None)
        try:
            return validate_pi_node(cfg) if cfg else None
        except ValidationError:
            return None

    def saved_sims(self):
        saved = self._read_json("sims.json", {})
        out = {}
        for k in SIMS:
            try:
                out[k] = validate_sim(k, saved.get(k) or {})
            except ValidationError:
                out[k] = dict(DEFAULT_SIM[k])
        return out

    def demo(self):
        return dict(self._demo)

    def _set_demo(self, state):
        self._demo = state
        self._write("demo.json", json.dumps(state))

    def _systemctl(self, verb, unit):
        code, out, err = self.run(["systemctl", "--no-ask-password", verb, unit], timeout=20.0)
        if code != 0:
            msg = (err or out).strip().splitlines()
            raise ControlError(f"systemctl {verb} {unit} failed: {msg[-1] if msg else code}"
                               + (" (is the polkit rule installed? see README)"
                                  if "denied" in (err or "").lower() or "authent" in (err or "").lower()
                                  else ""))

    # --- status
    def refresh(self):
        units = [PI_UNIT] + [u for u, _ in SIMS.values()]
        props = "Id,LoadState,ActiveState,SubState,Result,ExecMainStatus,ActiveEnterTimestamp,InvocationID"
        try:
            code, out, _ = self.run(["systemctl", "show", "-p", props, "--timestamp=unix"] + units,
                                    timeout=5.0)
        except (OSError, subprocess.SubprocessError) as error:
            with self.lock:
                self.available = False
                self.last_error = str(error)
            return
        parsed, cur = {}, {}
        for line in (out or "").splitlines() + [""]:
            if not line.strip():
                if cur.get("Id"):
                    parsed[cur["Id"]] = cur
                cur = {}
                continue
            k, _, v = line.partition("=")
            cur[k] = v
        with self.lock:
            self.units = parsed
            self.updated = time.time()
            self.available = code == 0 and parsed.get(PI_UNIT, {}).get("LoadState") == "loaded"

    def _unit(self, unit):
        u = self.units.get(unit) or {}
        since = u.get("ActiveEnterTimestamp", "")
        since_ms = int(float(since.lstrip("@")) * 1000) if since.startswith("@") else None
        return {"active": u.get("ActiveState") in ("active", "activating", "reloading"),
                "state": u.get("ActiveState", "unknown"), "sub": u.get("SubState", ""),
                "result": u.get("Result", ""), "exit": u.get("ExecMainStatus", ""),
                "since_ms": since_ms, "installed": u.get("LoadState") == "loaded",
                "invocation": u.get("InvocationID", "")}

    def summary(self):
        """Small state for every UI tick."""
        with self.lock:
            node = (self.sysinfo() or {}).get("pi_node") or {}
            pi = self._unit(PI_UNIT)
            # sysinfo looks once per second: check that the process still exists
            alive = bool(node.get("running")) and os.path.exists(f"/proc/{node.get('pid')}")
            pi["process_running"] = alive or pi["active"]
            pi["manual"] = alive and not pi["active"]
            sims = {k: self._unit(u) for k, (u, _) in SIMS.items()}
            remote = self.remote()
            simulation = any(s["active"] for s in sims.values()) or remote["active"]
            return {"available": bool(self.available), "pi_node": pi, "sims": sims,
                    "remote": remote, "simulation": simulation,
                    "demo_where": self._demo.get("where", "pi"),
                    "configured": (self.dir / "pi_node.json").exists(),
                    "demo": bool(self._demo.get("active")) and simulation}

    def console(self, lines=30):
        inv = self._unit(PI_UNIT)["invocation"]
        argv = ["journalctl", "--no-pager", "-o", "cat", "-n", str(int(lines))]
        argv += [f"_SYSTEMD_INVOCATION_ID={inv}"] if inv else ["-u", PI_UNIT]
        try:
            code, out, err = self.run(argv, timeout=5.0)
        except (OSError, subprocess.SubprocessError) as error:
            return [f"(console not readable: {error})"]
        if code != 0:
            return [f"(console not readable: {(err or '').strip()[:200]})"]
        return out.splitlines()[-lines:]

    def details(self):
        if time.time() - self.updated > 2.0:
            self.refresh()
        s = self.summary()
        s["pi_config"] = self.saved_pi()
        s["pi_defaults"] = DEFAULT_PI
        s["sim_options"] = self.saved_sims()
        s["console"] = self.console()
        s["demo_state"] = self.demo()
        return s

    # --- real devices (for confirmations and conflicts)
    def real_controllers(self):
        devs = self.devices()
        if not devs:
            return []
        sim_ips = {None, LOOPBACK}
        remote = self.remote()
        if remote["active"]:
            sim_ips.add(remote["laptop_ip"])   # controllers simulated on the laptop
        return [c["id"] for c in devs.get("controllers", [])
                if c.get("state") == "connected" and c.get("ip") not in sim_ips]

    # --- simulators on a laptop (tools/sim_agent.py), reported by the dashboard page
    def set_remote(self, active, laptop_ip=None, sims=None):
        if not active:
            self._remote = {"active": False}
            return {"ok": True}
        sims = sims if isinstance(sims, list) else []
        if not all(k in SIMS for k in sims):
            raise ValidationError("unknown simulator")
        self._remote = {"active": True, "laptop_ip": ipv4(laptop_ip, "Laptop IP"),
                        "sims": sorted(set(sims)), "t": time.monotonic()}
        return {"ok": True}

    def remote(self):
        """Laptop simulators count while the page keeps reporting them (every 2 s)."""
        r = self._remote
        if r.get("active") and time.monotonic() - r["t"] < REMOTE_TTL_S:
            return {"active": True, "laptop_ip": r["laptop_ip"], "sims": r["sims"]}
        return {"active": False, "laptop_ip": None, "sims": []}

    # --- pi_node
    def _running_cfg(self):
        node = (self.sysinfo() or {}).get("pi_node") or {}
        return node.get("config") if node.get("running") else None

    def _stop_pi(self):
        self.refresh()
        s = self.summary()["pi_node"]
        if s["active"]:
            self._systemctl("stop", PI_UNIT)
        elif s["manual"]:
            pid = ((self.sysinfo() or {}).get("pi_node") or {}).get("pid")
            try:
                if not os.path.exists(f"/proc/{int(pid)}"):
                    return                      # already gone
                with open(f"/proc/{int(pid)}/comm") as f:
                    if f.read().strip() != "pi_node":
                        raise ControlError("pi_node process changed, not stopped")
                os.kill(int(pid), signal.SIGINT)   # same as Ctrl+C: answers open samples
            except (OSError, TypeError, ValueError) as error:
                raise ControlError(f"could not stop the pi_node started in a terminal: {error}")
            for _ in range(30):
                if not os.path.exists(f"/proc/{int(pid)}"):
                    break
                time.sleep(0.1)

    def _start_pi(self, cfg):
        self._write("pi_node.env", env_file_text("PI_NODE_ARGS", pi_node_argv(cfg)))
        self._systemctl("start", PI_UNIT)
        # pi_node exits at once on a bad configuration (port in use, bad host): report it
        deadline = time.time() + 1.5
        while time.time() < deadline:
            time.sleep(0.3)
            self.refresh()
            u = self._unit(PI_UNIT)
            if u["state"] == "failed" or (u["state"] == "inactive" and u["result"] != "success"):
                lines = [ln for ln in self.console(8) if ln.strip()]
                raise ControlError("pi_node stopped right after the start: "
                                   + (lines[-1] if lines else u["result"]), 500, console=lines)

    def pi_node(self, action, cfg=None, confirm=False):
        with self.op_lock:
            if action not in ("start", "stop", "restart"):
                raise ValidationError("unknown action")
            self.refresh()
            state = self.summary()["pi_node"]
            if action == "start" and (state["active"] or state["manual"]):
                raise ControlError("pi_node is already running" + (
                    " (started in a terminal; stop it there or use Stop)" if state["manual"] else ""),
                    409)
            real = self.real_controllers()
            if action in ("stop", "restart") and real and not confirm:
                raise ControlError(f"Real controller{'s' if len(real) > 1 else ''} "
                                   f"{', '.join(map(str, real))} connected: stopping pi_node "
                                   "interrupts them.", 409, need_confirm=True)
            if action in ("start", "restart"):
                cfg = validate_pi_node(cfg if cfg is not None else self.saved_pi())
                self._write("pi_node.json", json.dumps(cfg, indent=1))
            if action in ("stop", "restart"):
                self._stop_pi()
                demo = self.demo()
                if demo.get("active"):
                    demo["started_pi_node"] = False   # a demo must not stop a pi_node it did not start
                    self._set_demo(demo)
            if action in ("start", "restart"):
                self._start_pi(cfg)
            self.refresh()
            return {"ok": True}

    # --- simulators
    def _check_sim(self, kind, pi_cfg):
        if kind == "unity":
            host = (pi_cfg or {}).get("unity_host")
            if host != LOOPBACK:
                raise ControlError("The Unity simulator on the Pi only works when pi_node sends to "
                                   f"127.0.0.1 (now: {host or 'pi_node not running'}). Use "
                                   "'Run demo', or set the Unity IP to 127.0.0.1.", 409)
            devs = self.devices() or {}
            u = devs.get("unity") or {}
            if u.get("state") == "connected" and u.get("ip") not in (None, LOOPBACK):
                raise ControlError(f"A real Unity ({u.get('ip')}) is answering.", 409)

    def _ids_for_sim(self, pi_cfg):
        ids = sorted(int(k) for k in ((pi_cfg or {}).get("controllers") or {}))
        real = set(self.real_controllers())
        ids = [i for i in ids if i not in real]
        if not ids:
            raise ControlError("No controller ID left to simulate: all configured controllers are "
                               "real and connected (or pi_node is not running).", 409)
        return ids

    def _start_sim(self, kind, opts, pi_cfg):
        self._check_sim(kind, pi_cfg)
        ids = self._ids_for_sim(pi_cfg) if kind == "controllers" else None
        self._write(SIM_ENV[kind], env_file_text("SIM_ARGS", sim_argv(kind, opts, ids)))
        unit = SIMS[kind][0]
        self._systemctl("restart", unit)

    def sim(self, kind, action, opts=None):
        with self.op_lock:
            if kind not in SIMS:
                raise ValidationError("unknown simulator")
            if action == "stop":
                self._systemctl("stop", SIMS[kind][0])
            elif action == "start":
                opts = validate_sim(kind, opts if opts is not None else self.saved_sims()[kind])
                saved = self.saved_sims()
                saved[kind] = opts
                self._write("sims.json", json.dumps(saved, indent=1))
                self._start_sim(kind, opts, self._running_cfg())
            else:
                raise ValidationError("unknown action")
            self.refresh()
            return {"ok": True}

    def run_demo(self, force=False, options=None, laptop_ip=None):
        """Demo: pi_node with Unity at 127.0.0.1 plus the simulators on the Pi, or, with
        laptop_ip, pi_node with Unity at that laptop; the page then starts the
        simulators there through tools/sim_agent.py."""
        target = ipv4(laptop_ip, "Laptop IP") if laptop_ip is not None else LOOPBACK
        with self.op_lock:
            if options is not None:     # simulator options from the form, saved for next time
                if not isinstance(options, dict):
                    raise ValidationError("bad simulator options")
                opts = {k: validate_sim(k, options.get(k) or {}) for k in SIMS}
                self._write("sims.json", json.dumps(opts, indent=1))
            self.refresh()
            state = self.summary()["pi_node"]
            running = self._running_cfg()
            started = False
            if running and running.get("unity_host") != target:
                if not force:
                    raise ControlError(
                        f"pi_node is running with Unity at {running.get('unity_host')}. "
                        f"Restart it with Unity at {target} for the demo?", 409, need_force=True)
                if self.real_controllers():
                    raise ControlError("Real controllers are connected; stop the real test first.", 409)
                self._stop_pi()
                running = None
            if not (state["active"] or state["manual"]) or running is None:
                base = self.saved_pi() or validate_pi_node({**DEFAULT_PI, "unity_host": target})
                demo_cfg = validate_pi_node({**base, "unity_host": target})
                self._start_pi(demo_cfg)
                started = True
                for _ in range(20):        # wait until the sysinfo thread sees the process
                    running = self._running_cfg()
                    if running:
                        break
                    time.sleep(0.2)
                if not running:
                    running = {"unity_host": target,
                               "controllers": {c["id"]: c for c in demo_cfg["controllers"]}}
            self._set_demo({"active": True, "started_pi_node": started,
                            "where": "laptop" if laptop_ip is not None else "pi",
                            "since_ms": int(time.time() * 1000)})
            if laptop_ip is not None:
                self.refresh()
                return {"ok": True, "started_pi_node": started, "unity_host": target,
                        "ids": self._ids_for_sim(running)}
            opts = self.saved_sims()
            for kind in ("unity", "controllers", "camera"):
                self._start_sim(kind, opts[kind], running)
            self.refresh()
            return {"ok": True, "started_pi_node": started}

    def stop_demo(self):
        with self.op_lock:
            demo = self.demo()
            errors = []
            for unit, _ in SIMS.values():
                try:
                    self._systemctl("stop", unit)
                except ControlError as error:
                    errors.append(str(error))
            if demo.get("started_pi_node"):
                try:
                    self._stop_pi()
                except ControlError as error:
                    errors.append(str(error))
            self._set_demo({"active": False})
            self._remote = {"active": False}
            self.refresh()
            if errors:
                raise ControlError("; ".join(errors))
            return {"ok": True}

    @staticmethod
    def _cgroups():
        """Which units have a cgroup (= are running): a cheap check without systemd.
        Each `systemctl show` costs systemd itself noticeable CPU on a Pi 3."""
        base = "/sys/fs/cgroup/system.slice/"
        paths = [base + PI_UNIT] + [base + "system-motion\\x2dsim.slice/" + u for u, _ in SIMS.values()]
        return tuple(os.path.isdir(p) for p in paths)

    def loop(self, watched):
        """Background refresh: checks the cgroups every second while somebody watches
        (else every 5 s) and asks systemd only on a change or every 30 s."""
        last = None
        while True:
            try:
                sig = self._cgroups()
                if sig != last or time.time() - self.updated > 30.0:
                    last = sig
                    self.refresh()
            except Exception as error:  # noqa: BLE001 - keep the thread alive
                self.last_error = str(error)
            time.sleep(1.0 if watched() else 5.0)
