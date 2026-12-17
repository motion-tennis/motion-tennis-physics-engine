# SPDX-License-Identifier: MIT
"""Host information for the dashboard (read-only, from /proc and /sys).

Runs on its own thread at 1 Hz and publishes an immutable dict by reference
replacement, so the capture thread can read it without locking. Never
touches pi_node beyond reading /proc/<pid>/{comm,cmdline,stat,status}.
"""

import fcntl
import os
import socket
import struct
import threading
import time

SIOCGIFADDR = 0x8915
SIOCGIFNETMASK = 0x891B
CLK_TCK = os.sysconf("SC_CLK_TCK")
DEFAULT_PORTS = {"controller": 41000, "camera": 41020, "unity": 41050, "pi_unity": 41051}


def _read(path, default=None):
    try:
        with open(path, "rb") as f:
            return f.read()
    except OSError:
        return default


def interfaces():
    out = []
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        for _index, name in socket.if_nameindex():
            item = {"name": name, "ip": None, "netmask": None,
                    "up": (_read(f"/sys/class/net/{name}/operstate", b"") or b"").strip().decode()
                    in ("up", "unknown")}
            req = struct.pack("256s", name.encode()[:15])
            try:
                item["ip"] = socket.inet_ntoa(fcntl.ioctl(s.fileno(), SIOCGIFADDR, req)[20:24])
                item["netmask"] = socket.inet_ntoa(
                    fcntl.ioctl(s.fileno(), SIOCGIFNETMASK, req)[20:24])
            except OSError:
                pass
            out.append(item)
    finally:
        s.close()
    return out


def default_route_iface():
    raw = _read("/proc/net/route", b"").decode(errors="replace").splitlines()[1:]
    for line in raw:
        parts = line.split()
        if len(parts) > 2 and parts[1] == "00000000":
            return parts[0]
    return None


def wifi():
    lines = (_read("/proc/net/wireless", b"") or b"").decode(errors="replace").splitlines()[2:]
    out = []
    for line in lines:
        name, _, rest = line.partition(":")
        parts = rest.split()
        if len(parts) >= 3:
            out.append({"iface": name.strip(), "link": parts[1].rstrip("."),
                        "level_dbm": parts[2].rstrip("."),
                        "noise": parts[3].rstrip(".") if len(parts) > 3 else None})
    return out


def parse_pi_node_args(args):
    cfg = {"unity_host": "127.0.0.1", "ports": dict(DEFAULT_PORTS), "controllers": {},
           "result_timeout_ms": 40.0, "cue_cutoff_ms": 40.0, "journal": None,
           "duration_s": None}
    keys = {"--unity-port": "unity", "--unity-listen-port": "pi_unity",
            "--controller-port": "controller", "--camera-port": "camera"}
    i = 0
    while i < len(args):
        a = args[i]
        v = args[i + 1] if i + 1 < len(args) else None
        if a in keys and v is not None:
            try:
                cfg["ports"][keys[a]] = int(v)
            except ValueError:
                pass
            i += 2
            continue
        if a == "--unity-host" and v is not None:
            cfg["unity_host"] = v
        elif a == "--controller" and v is not None:
            parts = v.split(":")
            try:
                cid = int(parts[0])
                cfg["controllers"][cid] = {
                    "slot": int(parts[1]) if len(parts) > 1 else None,
                    "person": int(parts[2]) if len(parts) > 2 else None,
                    "hand": parts[3] if len(parts) > 3 else None}
            except ValueError:
                pass
        elif a in ("--result-timeout-ms", "--cue-cutoff-ms", "--duration-s") and v is not None:
            try:
                cfg[a[2:].replace("-", "_")] = float(v)
            except ValueError:
                pass
        elif a == "--journal" and v is not None:
            cfg["journal"] = v
        else:
            i += 1
            continue
        i += 2
    if not cfg["controllers"]:
        cfg["controllers"] = {1: {"slot": 1, "person": 1, "hand": "R"}}  # pi_node default
    return cfg


class ProcCpu:
    def __init__(self):
        self.last = {}

    def sample(self, pid, now):
        raw = _read(f"/proc/{pid}/stat")
        if raw is None:
            return None, None
        fields = raw.rsplit(b")", 1)[1].split()
        ticks = int(fields[11]) + int(fields[12])
        rss_kb = int(fields[21]) * os.sysconf("SC_PAGE_SIZE") // 1024
        prev = self.last.get(pid)
        self.last[pid] = (now, ticks)
        if prev is None or now <= prev[0]:
            return None, rss_kb
        return round(100.0 * (ticks - prev[1]) / CLK_TCK / (now - prev[0]), 1), rss_kb


class SysInfo:
    def __init__(self, ports):
        self.ports = ports
        self.info = {}
        self.cpu = ProcCpu()
        self.pi_node_pid = None
        self.next_scan = 0.0
        self.capture_stats = lambda: {}
        self.boot_id = (_read("/proc/sys/kernel/random/boot_id", b"") or b"").strip().decode()
        self.hostname = socket.gethostname()
        self._stop = threading.Event()

    def _find_pi_node(self, now):
        if self.pi_node_pid is not None:
            comm = _read(f"/proc/{self.pi_node_pid}/comm")
            if comm is not None and comm.strip() == b"pi_node":
                return self.pi_node_pid
            self.pi_node_pid = None
        if now < self.next_scan:
            return None
        self.next_scan = now + 2.0
        for entry in os.listdir("/proc"):
            if entry.isdigit():
                comm = _read(f"/proc/{entry}/comm")
                if comm is not None and comm.strip() == b"pi_node":
                    self.pi_node_pid = int(entry)
                    return self.pi_node_pid
        return None

    def update(self):
        now = time.monotonic()
        pid = self._find_pi_node(now)
        node = {"running": pid is not None}
        if pid is not None:
            args = (_read(f"/proc/{pid}/cmdline", b"") or b"").split(b"\0")
            args = [a.decode(errors="replace") for a in args if a]
            cfg = parse_pi_node_args(args[1:])
            cpu, rss = self.cpu.sample(pid, now)
            stat = _read(f"/proc/{pid}/stat", b"").rsplit(b")", 1)[1].split()
            uptime_s = float((_read("/proc/uptime", b"0") or b"0").split()[0])
            started = int(stat[19]) / CLK_TCK if len(stat) > 19 else None
            node.update(pid=pid, cmdline=" ".join(args), config=cfg, cpu_pct=cpu, rss_kb=rss,
                        running_s=round(uptime_s - started, 1) if started else None,
                        nice=int(stat[16]) if len(stat) > 16 else None,
                        ports_differ=cfg["ports"] != self.ports)
        own_cpu, own_rss = self.cpu.sample(os.getpid(), now)
        ifs = interfaces()
        route_if = default_route_iface()
        primary = next((i["ip"] for i in ifs if i["name"] == route_if and i["ip"]), None) or \
            next((i["ip"] for i in ifs if i["name"] != "lo" and i["ip"]), None)
        temp = _read("/sys/class/thermal/thermal_zone0/temp")
        load = (_read("/proc/loadavg", b"") or b"").split()[:3]
        mem = {}
        for line in (_read("/proc/meminfo", b"") or b"").decode().splitlines()[:3]:
            k, _, v = line.partition(":")
            mem[k] = int(v.split()[0]) // 1024 if v.split() else None
        throttled = _read("/sys/devices/platform/soc/soc:firmware/get_throttled")
        self.info = {
            "hostname": self.hostname,
            "pi_node": node,
            "dashboard": {"pid": os.getpid(), "cpu_pct": own_cpu, "rss_kb": own_rss,
                          "nice": os.nice(0)},
            "interfaces": ifs,
            "default_iface": route_if,
            "primary_ip": primary,
            "wifi": wifi(),
            "temp_c": round(int(temp) / 1000.0, 1) if temp else None,
            "load": [float(x) for x in load],
            "mem_mb": mem,
            "throttled": throttled.strip().decode() if throttled else None,
            "cpus": os.cpu_count(),
            "capture": self.capture_stats(),
        }

    def run(self):
        while not self._stop.is_set():
            try:
                self.update()
            except Exception as error:  # noqa: BLE001 - diagnostics must keep running
                self.info = dict(self.info, error=str(error))
            self._stop.wait(1.0)

    def start(self):
        threading.Thread(target=self.run, name="sysinfo", daemon=True).start()
