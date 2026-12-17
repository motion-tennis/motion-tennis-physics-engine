# SPDX-License-Identifier: MIT
"""Traffic analysis for the passive Pi dashboard.

Input: UDP datagrams (and ICMP errors) captured passively on the Pi with a
kernel timestamp each. Output: device state, rates, per-transaction timing
legs, link quality and decoded samples for the web UI.

Every method here runs on the capture thread only, so no locking is needed.
Per-datagram work is O(1); percentiles are computed only in stats(), which the
caller runs at a low rate (2 Hz). All tables are bounded and every eviction
is counted.

Transaction identity: (controller_id, boot7, request_seq), where boot7 is the
first seven bytes of the controller's 16-byte boot session, exactly as
pi_node maps it into InputIdentity.controller_boot_session.

Legs (all from kernel capture timestamps on the Pi, one clock):
  pi_in      controller_input arrival      -> racket_input leaves the Pi
  unity_rtt  racket_input leaves the Pi    -> input_result arrives at the Pi
  pi_out     input_result arrival          -> feedback_result leaves the Pi
  total      controller_input arrival      -> feedback_result leaves the Pi
Pi internal detail (pi_node's own CLOCK_MONOTONIC stamps mapped to the
capture clock CLOCK_REALTIME with an offset measured on the same host):
  pi_wake    kernel arrival  -> pi_node recvfrom (capture_pi_us)
  pi_fuse    capture_pi_us   -> fusion_pi_us
  pi_send    fusion_pi_us    -> racket_input on the wire tap
  out_proc   input_result arrival -> feedback sent_time_us (pi_node stamp)
  out_send   feedback sent_time_us -> feedback on the wire tap
"""

import bisect
import collections
import itertools
import math

LEGS = ("pi_in", "unity_rtt", "pi_out", "total")
DETAIL_LEGS = ("pi_wake", "pi_fuse", "pi_send", "out_proc", "out_send")

# Expected rates (runbook).
CONTROLLER_HZ = 200.0
STATUS_HZ = 10.0
CAMERA_HZ = 30.0
CONNECTED_S = 0.5          # pi_node uses the same 500 ms for "connected"
PI_TIMEOUT_MS = 40.0       # pi_node --result-timeout-ms default
ESP32_EXPIRY_MS = 50.0     # controller transaction expiry

HIST_PER_DECADE = 40
HIST_LOG_MIN = -3          # 1 us (values are in ms)
HIST_BINS = 7 * HIST_PER_DECADE  # up to 10 s
WINDOW_S = 10.0            # "recent" window for exact percentiles
WINDOW_BUCKETS = int(WINDOW_S * 2)  # closed 0.5 s buckets kept in the window
WINDOW_MAX = 8000          # hard cap per distribution window
SERIES_LEN = 240           # 2 min of 0.5 s points
OPEN_TIMEOUT_NS = 2_000_000_000
MAX_OPEN = 20000
DONE_CAP = 16384
MISSING_CAP = 4096

OUTCOMES_V03 = ("OUTCOME_UNSPECIFIED", "HIT", "MISS", "INVALID_INPUT", "TRACKING_UNAVAILABLE",
                "STALE_INPUT", "STATE_CONFLICT", "TIMEOUT", "OVERLOADED", "INTERNAL_ERROR")
CUES_V03 = ("NONE", "HIT", "MISS", "FAULT")
DISPOSITIONS = ("DISPOSITION_UNSPECIFIED", "APPLIED_NO_CONTACT", "HIT", "COMPLETED_MISS",
                "INVALID_INPUT", "TECHNICAL_FAILURE")
SERVE_DISP = ("SERVE_NOT_SUPPLIED", "SERVE_USED", "SERVE_IRRELEVANT_PHASE", "SERVE_WRONG_SERVER",
              "SERVE_STALE", "SERVE_DUPLICATE")
QUALITIES = ("UNSPECIFIED", "GOOD", "IMU_ONLY", "SENSOR_SATURATED")


def _name(table, value):
    return table[value] if 0 <= value < len(table) else f"UNKNOWN_{value}"


def bin_of(v):
    if v <= 0.001:
        return 0
    b = int((math.log10(v) - HIST_LOG_MIN) * HIST_PER_DECADE)
    return b if b < HIST_BINS else HIST_BINS - 1


def bin_mid(b):
    return 10 ** ((b + 0.5) / HIST_PER_DECADE + HIST_LOG_MIN)


def percentile(sorted_values, p):
    """Nearest-rank percentile (same definition as tools/motion_proto.py)."""
    if not sorted_values:
        return None
    rank = max(1, math.ceil(p / 100.0 * len(sorted_values)))
    return sorted_values[rank - 1]


def _r(v, nd=3):
    return None if v is None else round(v, nd)


_LOG10 = math.log10
_EDGES = [10 ** (b / HIST_PER_DECADE + HIST_LOG_MIN) for b in range(HIST_BINS + 1)]
_INF = float("inf")


class Dist:
    """Distribution of a value in ms: all-time counters + log histogram, an
    exact sliding window of raw values (WINDOW_S) and 0.5 s series points
    (p50/p99/max). add() is O(1); sorting happens only in summary()."""

    __slots__ = ("n", "total", "vmin", "vmax", "hist", "wv", "wcounts", "pending", "series",
                 "over_pi", "over_esp")

    def __init__(self):
        self.n = 0
        self.total = 0.0
        self.vmin = _INF
        self.vmax = -_INF
        self.hist = [0] * HIST_BINS
        self.wv = collections.deque()       # window values (floats: C-speed sort)
        self.wcounts = collections.deque()  # values per closed 0.5 s bucket
        self.pending = 0                    # values in the open bucket
        self.series = collections.deque(maxlen=SERIES_LEN)
        self.over_pi = 0
        self.over_esp = 0

    def add(self, v):
        self.n += 1
        self.total += v
        if v < self.vmin:
            self.vmin = v
        if v > self.vmax:
            self.vmax = v
        if v > PI_TIMEOUT_MS:
            self.over_pi += 1
            if v > ESP32_EXPIRY_MS:
                self.over_esp += 1
        if v > 0.001:
            b = int((_LOG10(v) - HIST_LOG_MIN) * HIST_PER_DECADE)
            self.hist[b if b < HIST_BINS else HIST_BINS - 1] += 1
        else:
            self.hist[0] += 1
        self.wv.append(v)
        self.pending += 1

    def bucket_values(self):
        """Values of the open 0.5 s bucket."""
        k, wv = self.pending, self.wv
        if not k:
            return []
        return list(wv)[-k:]

    def close_bucket(self, t_ms):
        """Closes the 0.5 s bucket: one series point, and the window keeps the
        last WINDOW_BUCKETS closed buckets plus the open one."""
        self.series.append(series_point(t_ms, self.bucket_values()))
        self.wcounts.append(self.pending)
        self.pending = 0
        wv, wc = self.wv, self.wcounts
        while len(wc) > WINDOW_BUCKETS:
            for _ in range(wc.popleft()):
                wv.popleft()
        excess = len(wv) - WINDOW_MAX
        while excess > 0 and wc:
            k = min(excess, wc[0])
            for _ in range(k):
                wv.popleft()
            excess -= k
            if k == wc[0]:
                wc.popleft()
            else:
                wc[0] -= k

    @property
    def min_or_none(self):
        return self.vmin if self.n else None

    @property
    def max_or_none(self):
        return self.vmax if self.n else None

    def _alltime_pct(self, p):
        if self.n == 0:
            return None
        rank = max(1, math.ceil(p / 100.0 * self.n))
        acc = 0
        for b, c in enumerate(self.hist):
            acc += c
            if acc >= rank:
                return min(max(bin_mid(b), self.vmin), self.vmax)
        return self.vmax

    def summary(self, with_hist=True, vals=None):
        """vals: the window values already sorted (else sorted here)."""
        if vals is None:
            vals = sorted(self.wv)
        recent = {"n": len(vals)}
        if vals:
            nv = len(vals)
            recent.update(min=_r(vals[0]), p50=_r(percentile(vals, 50)),
                          p95=_r(percentile(vals, 95)), p99=_r(percentile(vals, 99)),
                          max=_r(vals[-1]), mean=_r(sum(vals) / nv),
                          over_pi=nv - bisect.bisect_right(vals, PI_TIMEOUT_MS),
                          over_esp=nv - bisect.bisect_right(vals, ESP32_EXPIRY_MS))
        out = {
            "recent": recent,
            "all": {"n": self.n, "min": _r(self.min_or_none), "max": _r(self.max_or_none),
                    "mean": _r(self.total / self.n) if self.n else None,
                    "p50": _r(self._alltime_pct(50)), "p95": _r(self._alltime_pct(95)),
                    "p99": _r(self._alltime_pct(99)),
                    "over_pi": self.over_pi, "over_esp": self.over_esp},
        }
        if with_hist:
            out["hist"] = _sorted_hist(vals)
        return out

    def export(self):
        out = self.summary(with_hist=False)
        out["hist_all"] = _compact(self.hist)
        out["hist_bins_per_decade"] = HIST_PER_DECADE
        out["hist_log_min_ms"] = HIST_LOG_MIN
        return out

    @staticmethod
    def merged(dists, with_window=True):
        """A combined distribution (the "all controllers" scope), built on demand."""
        m = Dist()
        for d in dists:
            m.n += d.n
            m.total += d.total
            m.vmin = min(m.vmin, d.vmin)
            m.vmax = max(m.vmax, d.vmax)
            m.over_pi += d.over_pi
            m.over_esp += d.over_esp
            m.hist = [a + b for a, b in zip(m.hist, d.hist)]
            if with_window:
                m.wv.extend(d.wv)
        return m


def series_point(t_ms, values):
    if not values:
        return (t_ms, None, None, None, 0)
    s = sorted(values)
    return (t_ms, round(percentile(s, 50), 3), round(percentile(s, 99), 3), round(s[-1], 3),
            len(s))


def _sorted_hist(vals):
    """Log histogram (same bins as Dist.hist) of sorted values via bisection."""
    if not vals:
        return {"b0": 0, "c": []}
    b_lo, b_hi = bin_of(vals[0]), bin_of(vals[-1])
    counts = []
    prev = 0 if b_lo == 0 else bisect.bisect_left(vals, _EDGES[b_lo])
    for b in range(b_lo, b_hi + 1):
        idx = len(vals) if b == b_hi else bisect.bisect_left(vals, _EDGES[b + 1])
        counts.append(idx - prev)
        prev = idx
    return {"b0": b_lo, "c": counts}


def _compact(hist):
    first = next((i for i, c in enumerate(hist) if c), None)
    if first is None:
        return {"b0": 0, "c": []}
    last = max(i for i, c in enumerate(hist) if c)
    return {"b0": first, "c": hist[first:last + 1]}


class OwdTracker:
    """Relative one-way delay variation without clock sync.

    offset = arrival (Pi capture clock) - source timestamp (sender clock).
    The absolute offset is meaningless; its variation is the delay variation.
    Baseline: a line fitted through per-second minima (drift estimate), shifted
    down to the lowest minimum, so a value of 0 means "as fast as the fastest
    observed packet". Values are in ms."""

    __slots__ = ("sec", "sec_min", "minima", "a", "b", "t_ref", "run_min", "resets")

    def __init__(self):
        self.resets = 0
        self.reset()

    def reset(self):
        self.sec = None
        self.sec_min = None
        self.minima = collections.deque(maxlen=60)
        self.a = None
        self.b = 0.0
        self.t_ref = None
        self.run_min = None

    def drift_ppm(self):
        return round(self.b, 2) if self.a is not None and len(self.minima) >= 10 else None

    def add(self, arrival_us, source_us):
        off = arrival_us - source_us
        if self.a is not None:
            base = self.a + self.b * (arrival_us / 1e6 - self.t_ref)
            if abs(off - base) > 2_000_000:   # sender clock jumped (reboot, reset)
                self.resets += 1
                self.reset()
        sec = arrival_us // 1_000_000
        if self.sec is None or sec > self.sec:
            if self.sec is not None:
                self.minima.append((self.sec, self.sec_min))
                self._fit()
            self.sec = sec
            self.sec_min = off
        elif off < self.sec_min:
            self.sec_min = off
        if self.a is None:
            if self.run_min is None or off < self.run_min:
                self.run_min = off
            return (off - self.run_min) / 1000.0
        rel = off - (self.a + self.b * (arrival_us / 1e6 - self.t_ref))
        return rel / 1000.0 if rel > 0 else 0.0

    def _fit(self):
        pts = self.minima
        if self.t_ref is None:
            self.t_ref = pts[0][0]
        if len(pts) < 3:
            self.a = min(p[1] for p in pts)  # baseline: lowest minimum, no slope yet
            self.b = 0.0
            return
        n = len(pts)
        xs = [p[0] - self.t_ref for p in pts]
        ys = [p[1] for p in pts]
        mx = sum(xs) / n
        my = sum(ys) / n
        var = sum((x - mx) ** 2 for x in xs)
        b = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / var if var > 0 else 0.0
        if n < 10:
            b = 0.0
        self.b = b
        self.a = min(y - b * x for x, y in zip(xs, ys))


class ControllerState:
    __slots__ = ("cid", "ip", "port", "first_ns", "last_ns", "rx", "session", "boot", "highest",
                 "missing", "lost", "reordered", "dups", "restarts", "last_arrival_ns", "ia",
                 "owd", "owd_dist", "legs", "l_in", "l_rtt", "l_out", "l_tot", "outcomes", "cues", "unanswered",
                 "ri", "res", "fb", "pos_valid", "serve", "gesture", "saturated", "battery_mv",
                 "decode_errors", "last_outcome", "last_quality", "grip", "orientation_valid",
                 "res_last_ns", "fb_last_ns", "ri_last_ns", "slot")

    def __init__(self, cid):
        self.cid = cid
        self.ip = None
        self.port = None
        self.first_ns = None
        self.last_ns = None
        self.rx = 0
        self.session = None
        self.boot = None
        self.highest = 0
        self.missing = set()
        self.lost = 0
        self.reordered = 0
        self.dups = 0
        self.restarts = 0
        self.last_arrival_ns = None
        self.ia = Dist()
        self.owd = OwdTracker()
        self.owd_dist = Dist()
        self.l_in, self.l_rtt, self.l_out, self.l_tot = Dist(), Dist(), Dist(), Dist()
        self.legs = {"pi_in": self.l_in, "unity_rtt": self.l_rtt, "pi_out": self.l_out,
                     "total": self.l_tot}
        self.outcomes = collections.Counter()
        self.cues = collections.Counter()
        self.unanswered = 0
        self.ri = 0
        self.res = 0
        self.fb = 0
        self.pos_valid = 0
        self.serve = 0
        self.gesture = 0
        self.saturated = 0
        self.battery_mv = None
        self.decode_errors = 0
        self.last_outcome = None
        self.last_quality = None
        self.grip = None
        self.orientation_valid = None
        self.res_last_ns = None
        self.fb_last_ns = None
        self.ri_last_ns = None
        self.slot = None


class Tx:
    __slots__ = ("t_in", "t_ri", "t_res", "cid", "sampled", "tail", "detail")

    def __init__(self, t_in, cid, sampled, tail, detail):
        self.t_in = t_in
        self.t_ri = None
        self.t_res = None
        self.cid = cid
        self.sampled = sampled      # animation event
        self.tail = tail            # decoded rows in the live tail
        self.detail = detail        # Pi-internal detail legs (1 in 4 transactions)


class Ports:
    def __init__(self, controller=41000, camera=41020, unity=41050, pi_unity=41051):
        self.controller = controller
        self.camera = camera
        self.unity = unity
        self.pi_unity = pi_unity

    def as_dict(self):
        return {"controller": self.controller, "camera": self.camera, "unity": self.unity,
                "pi_unity": self.pi_unity}


class Limiter:
    """At most `rate` events per second (by capture time), burst `burst`."""
    __slots__ = ("rate", "burst", "tokens", "last", "dropped")

    def __init__(self, rate, burst):
        self.rate = rate
        self.burst = burst
        self.tokens = burst
        self.last = 0
        self.dropped = 0

    def allow(self, ts_ns):
        dt = (ts_ns - self.last) / 1e9
        self.last = ts_ns
        if dt > 0:
            self.tokens = min(self.burst, self.tokens + dt * self.rate)
        if self.tokens >= 1.0:
            self.tokens -= 1.0
            return True
        self.dropped += 1
        return False


def _ep(ip, port):
    return f"{ip}:{port}"


class Analyzer:
    def __init__(self, v3, v4, ports=None, tx_events_per_s=40.0, tail_tx_per_s=4.0):
        self.v3 = v3
        self.v4 = v4
        self.ports = ports or Ports()
        self.tx_events_per_s = tx_events_per_s
        self.tail_tx_per_s = tail_tx_per_s
        self.mono_to_real_ns = None   # CLOCK_REALTIME - CLOCK_MONOTONIC on this host
        self.reset_all(0)

    # ----------------------------------------------------------------- state
    def reset_all(self, now_ns):
        self.started_ns = now_ns
        self.reset_ns = now_ns
        self.c = collections.Counter()       # global counters (all integers)
        self.controllers = {}
        self.open = {}                       # key -> Tx (insertion ordered by t_in)
        self.done = {}                       # key -> outcome name (bounded, ordered)
        # The "all controllers" leg distributions are merged on demand from the
        # per-controller ones (stats/export); only their series is kept here.
        self.all_series = {leg: collections.deque(maxlen=SERIES_LEN) for leg in LEGS}
        self.detail = {leg: Dist() for leg in DETAIL_LEGS}
        self.outcomes = collections.Counter()
        self.dispositions = collections.Counter()
        self.serve_disp = collections.Counter()
        self.cues = collections.Counter()
        self.unity = {"ip": None, "port": None, "target_ip": None, "target_port": None,
                      "first_ns": None, "last_res_ns": None, "last_ri_ns": None,
                      "session": None, "sessions": 0, "seq_last": None, "seq_gaps": 0,
                      "tick_last": None, "tick_hist": collections.deque(maxlen=12),
                      "tick_rate": None, "foreign_pi_session": 0}
        self.camera = {"ip": None, "port": None, "first_ns": None, "last_ns": None,
                       "last_skel_ns": None, "frame_last": None, "frame_gaps": 0,
                       "frames": 0, "status_msgs": 0, "ready": None, "dropped_total": None,
                       "persons": [], "joints": None, "state": None, "decode_errors": 0,
                       "last_ia_ns": None}
        self.cam_ia = Dist()
        self.cam_owd = OwdTracker()
        self.cam_owd_dist = Dist()
        self.cam_proc = Dist()
        self.pi = {"session": None, "sessions": 0, "status": None, "status_ns": None,
                   "ri_seq_last": None, "ri_seq_gaps": 0, "fb_seq_last": None,
                   "fb_seq_gaps": 0, "status_baseline": None}
        self.icmp = collections.deque(maxlen=20)
        self.events = []
        self.tail = []
        self.tx_interval_ns = int(1e9 / self.tx_events_per_s)
        self.tail_interval_ns = int(1e9 / self.tail_tx_per_s)
        self.next_tx_sample = 0
        self.next_tail_sample = 0
        self.n_udp = 0
        self.lim_special = Limiter(25.0, 25)
        self.lim_tail_misc = {}
        self.rate_hist = collections.deque(maxlen=12)
        self.rates = {}
        self.ctrl_rates = {}
        self.last_bucket_ns = now_ns
        self.unknown_controllers = set()

    def reset_stats(self, now_ns):
        """Statistics reset (UI button): keeps device identities and pi_status."""
        keep_unity = {k: self.unity[k] for k in ("ip", "port", "target_ip", "target_port",
                                                  "session", "first_ns", "last_res_ns",
                                                  "last_ri_ns")}
        keep_camera = {k: self.camera[k] for k in ("ip", "port", "first_ns", "last_ns",
                                                    "last_skel_ns", "ready", "persons")}
        keep_pi = {k: self.pi[k] for k in ("session", "status", "status_ns")}
        old = self.controllers
        started = self.started_ns
        self.reset_all(now_ns)
        self.started_ns = started
        self.unity.update(keep_unity)
        self.camera.update(keep_camera)
        self.pi.update(keep_pi)
        if self.pi["status"] is not None:
            self.pi["status_baseline"] = dict(self.pi["status"]["counters"])
        for cid, o in old.items():
            n = self._ctrl(cid)
            n.ip, n.port, n.first_ns, n.last_ns = o.ip, o.port, o.first_ns, o.last_ns
            n.session, n.boot, n.highest, n.slot = o.session, o.boot, o.highest, o.slot
            n.last_arrival_ns = o.last_arrival_ns

    def _ctrl(self, cid):
        st = self.controllers.get(cid)
        if st is None:
            if len(self.controllers) >= 64:
                self.c["controller_table_full"] += 1
                return None
            st = self.controllers[cid] = ControllerState(cid)
        return st

    def _event(self, ev):
        if len(self.events) < 400:
            self.events.append(ev)
        else:
            self.c["events_dropped"] += 1

    def _tail(self, ts_ns, kind, src, dst, fields, level=0):
        if len(self.tail) < 200:
            self.tail.append({"t": ts_ns // 1_000_000, "us": (ts_ns // 1000) % 1000,
                              "k": kind, "s": src, "d": dst, "lv": level, "f": fields})
        else:
            self.c["tail_dropped"] += 1

    def _tail_misc_allowed(self, kind, ts_ns, interval_ns=1_000_000_000):
        last = self.lim_tail_misc.get(kind, 0)
        if ts_ns - last >= interval_ns:
            self.lim_tail_misc[kind] = ts_ns
            return True
        return False

    def _mono_to_real(self, mono_us):
        if self.mono_to_real_ns is None or not mono_us:
            return None
        return mono_us * 1000 + self.mono_to_real_ns

    # ------------------------------------------------------------- dispatch
    def handle(self, ts_ns, src, sport, dst, dport, payload):
        self.n_udp += 1
        p = self.ports
        if dport == p.controller:
            self._controller_input(ts_ns, src, sport, dst, dport, payload)
        elif sport == p.controller:
            self._feedback(ts_ns, src, sport, dst, dport, payload)
        elif dport == p.unity:
            self._pi_to_unity(ts_ns, src, sport, dst, dport, payload)
        elif dport == p.pi_unity:
            self._unity_to_pi(ts_ns, src, sport, dst, dport, payload)
        elif dport == p.camera:
            self._camera(ts_ns, src, sport, dst, dport, payload)
        else:
            self.c["udp_other"] += 1

    def handle_icmp(self, ts_ns, src, dst, icmp_type, code, orig_src, orig_dst, orig_sport,
                    orig_dport):
        self.c["icmp_errors"] += 1
        kind = {(3, 0): "net unreachable", (3, 1): "host unreachable",
                (3, 3): "port unreachable", (3, 9): "net prohibited",
                (3, 10): "host prohibited", (3, 13): "administratively prohibited"}.get(
                    (icmp_type, code), f"type {icmp_type} code {code}")
        item = {"t": ts_ns // 1_000_000, "from": src, "to": dst, "kind": kind,
                "orig": _ep(orig_dst, orig_dport), "orig_src": _ep(orig_src, orig_sport),
                "count": 1}
        if self.icmp and self.icmp[-1]["from"] == src and self.icmp[-1]["orig"] == item["orig"] \
                and self.icmp[-1]["kind"] == kind:
            self.icmp[-1]["count"] += 1
            self.icmp[-1]["t"] = item["t"]
        else:
            self.icmp.append(item)
        if self.lim_special.allow(ts_ns):
            self._event({"k": "icmp", "t": ts_ns // 1_000_000, "orig_port": orig_dport,
                         "to": orig_dst})
            self._tail(ts_ns, "icmp", src, dst, {"error": kind, "for": item["orig"]}, 2)

    # --------------------------------------------------------- controllers
    def _controller_input(self, ts_ns, src, sport, dst, dport, payload):
        c = self.c
        c["ctrl_datagrams"] += 1
        env = self.v3.Envelope()
        try:
            env.ParseFromString(payload)
            ok = env.WhichOneof("body") == "controller_input" and env.major == 0 \
                and env.minor == 3
        except Exception:  # noqa: BLE001 - any decode failure is counted
            ok = False
        if not ok:
            c["ctrl_decode_errors"] += 1
            if self.lim_special.allow(ts_ns):
                self._tail(ts_ns, "controller_input?", _ep(src, sport), _ep(dst, dport),
                           {"error": "undecodable or not motion.v03 controller_input",
                            "bytes": len(payload)}, 2)
            return
        ci = env.controller_input
        tr = ci.transaction
        cid = tr.controller_id
        st = self.controllers.get(cid) or self._ctrl(cid)
        if st is None:
            return
        sess = tr.session_id
        seq = tr.request_seq
        st.rx += 1
        st.ip = src
        st.port = sport
        if st.first_ns is None:
            st.first_ns = ts_ns
        st.last_ns = ts_ns
        if sess != st.session:
            if st.session is not None:
                st.restarts += 1
                c["ctrl_restarts"] += 1
                st.owd.reset()
                if self.lim_special.allow(ts_ns):
                    self._event({"k": "restart", "dev": "controller", "c": cid,
                                 "t": ts_ns // 1_000_000})
            st.session = sess
            st.boot = int.from_bytes(sess[:7], "big")
            st.highest = 0
            st.missing.clear()
            st.last_arrival_ns = None
        highest = st.highest
        if seq > highest:
            if highest and seq > highest + 1:
                gap = seq - highest - 1
                st.lost += gap
                c["ctrl_lost"] += gap
                if gap <= 64 and len(st.missing) + gap <= MISSING_CAP:
                    st.missing.update(range(highest + 1, seq))
                if self.lim_special.allow(ts_ns):
                    self._event({"k": "gap", "c": cid, "n": gap, "t": ts_ns // 1_000_000})
            st.highest = seq
            if st.last_arrival_ns is not None:
                st.ia.add((ts_ns - st.last_arrival_ns) / 1e6)
            st.last_arrival_ns = ts_ns
        elif seq in st.missing:
            st.missing.discard(seq)
            st.lost -= 1
            c["ctrl_lost"] -= 1
            st.reordered += 1
            c["ctrl_reordered"] += 1
        else:
            st.dups += 1
            c["ctrl_duplicates"] += 1
            if self.lim_special.allow(ts_ns):
                self._tail(ts_ns, "controller_input", _ep(src, sport), _ep(dst, dport),
                           {"c": cid, "seq": seq, "note": "repeated or older key (pi_node does "
                            "not answer it again)"}, 1)
            return
        # Relative one-way delay (controller clock vs Pi arrival).
        cap = ci.capture
        src_us = cap.value_us if cap.timing_valid else 0
        if not src_us:
            src_us = ci.t0_us
        if src_us:
            st.owd_dist.add(st.owd.add(ts_ns // 1000, src_us))
        if ci.sensor_saturated:
            st.saturated += 1
        if st.rx & 255 == 1:
            st.battery_mv = ci.battery_millivolts or st.battery_mv
        sampled = tail = False
        if ts_ns >= self.next_tx_sample:
            self.next_tx_sample = ts_ns + self.tx_interval_ns
            sampled = True
            if ts_ns >= self.next_tail_sample:
                self.next_tail_sample = ts_ns + self.tail_interval_ns
                tail = True
        key = (cid, st.boot, seq)
        open_ = self.open
        if key not in open_:
            open_[key] = Tx(ts_ns, cid, sampled, tail, (seq & 3) == 0)
            if len(open_) > MAX_OPEN:
                open_.pop(next(iter(open_)))
                c["open_evicted_capacity"] += 1
        if tail:
            w = ci.angular_velocity_rad_s
            f = ci.specific_force_m_s2
            self._tail(ts_ns, "controller_input", _ep(src, sport), _ep(dst, dport),
                       {"c": cid, "seq": seq, "sample": ci.sample_id,
                        "boot": f"{st.boot:014x}", "src_us": src_us,
                        "gyro": [round(w.x, 2), round(w.y, 2), round(w.z, 2)],
                        "acc": [round(f.x, 2), round(f.y, 2), round(f.z, 2)],
                        "sat": ci.sensor_saturated, "bat_mv": ci.battery_millivolts,
                        "bytes": len(payload)})

    def _feedback(self, ts_ns, src, sport, dst, dport, payload):
        c = self.c
        c["fb_datagrams"] += 1
        env = self.v3.Envelope()
        try:
            env.ParseFromString(payload)
            ok = env.WhichOneof("body") == "feedback_result"
        except Exception:  # noqa: BLE001
            ok = False
        if not ok:
            c["fb_decode_errors"] += 1
            return
        fb = env.feedback_result
        tr = fb.transaction
        cid = tr.controller_id
        seq = tr.request_seq
        sess = tr.session_id
        st = self.controllers.get(cid)
        boot = st.boot if st is not None and st.session == sess else \
            int.from_bytes(sess[:7], "big")
        key = (cid, boot, seq)
        o = fb.outcome
        outcome = OUTCOMES_V03[o] if o < len(OUTCOMES_V03) else f"UNKNOWN_{o}"
        cue = None
        eligible = False
        if fb.HasField("cue"):
            cm = fb.cue
            if cm.kind:
                cue = _name(CUES_V03, cm.kind)
                eligible = cm.electrical_eligible
                self.cues[cue + (" eligible" if eligible else " not eligible")] += 1
        self.outcomes[outcome] += 1
        # Pi feedback envelope sequence (one per reply): a gap means a capture miss.
        mseq = env.message_seq
        pi = self.pi
        last = pi["fb_seq_last"]
        if last is not None and mseq > last + 1:
            pi["fb_seq_gaps"] += mseq - last - 1
        pi["fb_seq_last"] = mseq
        if st is not None:
            st.fb += 1
            st.fb_last_ns = ts_ns
            st.outcomes[outcome] += 1
            st.last_outcome = outcome
            if cue:
                st.cues[cue] += 1
        tx = self.open.pop(key, None)
        total = pi_out = None
        if tx is not None:
            total = (ts_ns - tx.t_in) / 1e6
            t_res = tx.t_res
            if st is not None:
                st.l_tot.add(total)
                if t_res is not None:
                    pi_out = (ts_ns - t_res) / 1e6
                    st.l_out.add(pi_out)
            if t_res is not None and tx.detail and self.mono_to_real_ns is not None:
                sent_us = env.sent_time_us
                if sent_us:
                    sent = sent_us * 1000 + self.mono_to_real_ns
                    self._detail("out_proc", (sent - t_res) / 1e6)
                    self._detail("out_send", (ts_ns - sent) / 1e6)
            c["tx_completed"] += 1
            if total > PI_TIMEOUT_MS:
                c["tx_over_esp_budget" if total > ESP32_EXPIRY_MS else "tx_over_pi_budget"] += 1
            done = self.done
            if len(done) >= DONE_CAP:
                done.pop(next(iter(done)))
            done[key] = outcome
        elif key in self.done:
            c["fb_duplicate"] += 1
        else:
            c["fb_unmatched"] += 1
        special = cue is not None or (o != 1 and o != 2)
        emit = self.lim_special.allow(ts_ns) if special else (tx is not None and tx.sampled)
        tail = (tx is not None and tx.tail) or (special and emit)
        if not emit and not tail:
            return
        legs = None
        if tx is not None:
            legs = [_r((tx.t_ri - tx.t_in) / 1e6) if tx.t_ri else None,
                    _r((tx.t_res - tx.t_ri) / 1e6) if tx.t_res and tx.t_ri else None,
                    _r(pi_out), _r(total)]
        if emit:
            self._event({"k": "tx", "c": cid, "o": outcome, "cue": cue, "el": eligible,
                         "d": legs, "t": ts_ns // 1_000_000})
        if tail:
            level = 3 if cue else (0 if not special else 2)
            f = {"c": cid, "seq": seq, "outcome": outcome, "committed": fb.committed}
            if cue:
                f.update(cue=cue, cue_id=fb.cue.cue_id, eligible=eligible)
            if fb.reason:
                f["reason"] = fb.reason
            if fb.simulation_tick:
                f["unity_tick"] = fb.simulation_tick
            if legs:
                f["legs_ms"] = legs
            self._tail(ts_ns, "feedback_result", _ep(src, sport), _ep(dst, dport), f, level)

    def _detail(self, leg, v):
        if v < 0 or v > 10_000:
            self.c["detail_out_of_range"] += 1
            return
        self.detail[leg].add(v)

    # --------------------------------------------------------------- unity
    def _pi_to_unity(self, ts_ns, src, sport, dst, dport, payload):
        c = self.c
        env = self.v4.Envelope()
        try:
            env.ParseFromString(payload)
            body = env.WhichOneof("body")
            if env.major != 0 or env.minor != 4:
                body = None
        except Exception:  # noqa: BLE001
            body = None
        if body is None:
            c["pi_unity_decode_errors"] += 1
            return
        u = self.unity
        u["target_ip"] = dst
        u["target_port"] = dport
        pi = self.pi
        mseq = env.message_seq
        sender = env.sender_session_id
        if sender != pi["session"]:
            if pi["session"] is not None:
                pi["sessions"] += 1
                self._event({"k": "restart", "dev": "pi", "t": ts_ns // 1_000_000})
            pi["session"] = sender
            pi["status_baseline"] = None
        else:
            last = pi["ri_seq_last"]
            if last is not None and mseq > last + 1:
                pi["ri_seq_gaps"] += mseq - last - 1
        pi["ri_seq_last"] = mseq
        if body == "racket_input":
            c["racket_inputs"] += 1
            u["last_ri_ns"] = ts_ns
            ri = env.racket_input
            idn = ri.identity
            cid = idn.controller_id
            seq = idn.request_sequence
            key = (cid, idn.controller_boot_session, seq)
            st = self.controllers.get(cid)
            pv = ri.position_valid
            if pv:
                c["ri_position_valid"] += 1
            sc = ri.serve_candidate
            if sc:
                c["ri_serve_candidates"] += 1
            if st is not None:
                st.ri += 1
                st.ri_last_ns = ts_ns
                if pv:
                    st.pos_valid += 1
                if st.ri & 31 == 1:   # slow-changing fields: sampled
                    st.slot = idn.player_slot
                    st.last_quality = _name(QUALITIES, ri.quality)
                    st.orientation_valid = ri.orientation_valid
                    if pv:
                        g = ri.grip_position_m
                        st.grip = (round(g.x, 3), round(g.y, 3), round(g.z, 3))
                if sc:
                    st.serve += 1
                    gid = ri.gesture_id
                    if gid != st.gesture:
                        st.gesture = gid
                        c["serve_gestures"] += 1
                        self._event({"k": "serve", "c": cid, "g": gid, "t": ts_ns // 1_000_000})
                        self._tail(ts_ns, "racket_input", _ep(src, sport), _ep(dst, dport),
                                   {"c": cid, "seq": seq, "serve_candidate": True,
                                    "gesture": gid, "note": "new serve gesture"}, 3)
            tx = self.open.get(key)
            if tx is None:
                c["ri_unmatched"] += 1
                return
            if tx.t_ri is not None:
                c["ri_repeated"] += 1
                return
            tx.t_ri = ts_ns
            if st is not None:
                st.l_in.add((ts_ns - tx.t_in) / 1e6)
            off = self.mono_to_real_ns
            if tx.detail and off is not None:
                cap_us = ri.capture_pi_us
                fus_us = ri.fusion_pi_us
                if cap_us and fus_us:
                    cap = cap_us * 1000 + off
                    fus = fus_us * 1000 + off
                    self._detail("pi_wake", (cap - tx.t_in) / 1e6)
                    self._detail("pi_fuse", (fus - cap) / 1e6)
                    self._detail("pi_send", (ts_ns - fus) / 1e6)
            if tx.tail:
                g = ri.grip_position_m
                o = ri.orientation
                f = {"c": cid, "seq": seq, "sample": idn.sample_id,
                     "slot": idn.player_slot, "quality": _name(QUALITIES, ri.quality),
                     "position_valid": pv, "orientation_valid": ri.orientation_valid,
                     "quat": [round(o.x, 3), round(o.y, 3), round(o.z, 3), round(o.w, 3)]}
                if pv:
                    f["grip_m"] = [round(g.x, 3), round(g.y, 3), round(g.z, 3)]
                    f["cam_frame"] = ri.camera_frame_id
                if sc:
                    f["serve_candidate"] = True
                    f["gesture"] = ri.gesture_id
                f["pi_fusion_us"] = (ri.fusion_pi_us - ri.capture_pi_us
                                     if ri.fusion_pi_us >= ri.capture_pi_us else None)
                self._tail(ts_ns, "racket_input", _ep(src, sport), _ep(dst, dport), f)
        elif body == "pi_status":
            c["pi_status"] += 1
            s = env.pi_status
            counters = {"inputs_sent": s.inputs_sent, "results_accepted": s.results_accepted,
                        "timeouts": s.timeouts, "feedback_routed": s.feedback_routed,
                        "inputs_rejected": s.inputs_rejected,
                        "results_rejected": s.results_rejected, "replies_sent": s.replies_sent}
            status = {
                "pi_session_id": f"{s.pi_session_id:014x}", "pi_time_us": s.pi_time_us,
                "camera_connected": s.camera_connected,
                "camera_last_frame_age_ms": s.camera_last_frame_age_ms,
                "controllers": [{"controller_id": x.controller_id, "player_slot": x.player_slot,
                                 "connected": x.connected,
                                 "last_sample_age_ms": x.last_sample_age_ms,
                                 "samples_per_s": round(x.samples_per_s, 1)}
                                for x in s.controllers],
                "counters": counters,
            }
            pi["status"] = status
            pi["status_ns"] = ts_ns
            if pi["status_baseline"] is None:
                pi["status_baseline"] = dict(counters)
            if self._tail_misc_allowed("pi_status", ts_ns, 2_000_000_000):
                self._tail(ts_ns, "pi_status", _ep(src, sport), _ep(dst, dport),
                           {"camera": s.camera_connected,
                            "ctrl": [f"{x.controller_id}:{'up' if x.connected else 'DOWN'}:"
                                     f"{x.samples_per_s:.0f}Hz" for x in s.controllers],
                            **counters})
            if self._tail_misc_allowed("ev_status", ts_ns, 500_000_000):
                self._event({"k": "status", "t": ts_ns // 1_000_000})
        else:
            c["pi_unity_unexpected"] += 1

    def _unity_to_pi(self, ts_ns, src, sport, dst, dport, payload):
        c = self.c
        c["unity_datagrams"] += 1
        env = self.v4.Envelope()
        try:
            env.ParseFromString(payload)
            ok = env.WhichOneof("body") == "input_result" and env.major == 0 and env.minor == 4
        except Exception:  # noqa: BLE001
            ok = False
        if not ok:
            c["unity_decode_errors"] += 1
            if self.lim_special.allow(ts_ns):
                self._tail(ts_ns, "input_result?", _ep(src, sport), _ep(dst, dport),
                           {"error": "undecodable, wrong version or not input_result",
                            "bytes": len(payload)}, 2)
            return
        res = env.input_result
        idn = res.identity
        u = self.unity
        u["ip"] = src
        u["port"] = sport
        if u["first_ns"] is None:
            u["first_ns"] = ts_ns
        u["last_res_ns"] = ts_ns
        c["input_results"] += 1
        usess = res.unity_session_id
        mseq = env.message_seq
        if usess != u["session"]:
            if u["session"] is not None:
                u["sessions"] += 1
                self._event({"k": "restart", "dev": "unity", "t": ts_ns // 1_000_000})
                self._tail(ts_ns, "input_result", _ep(src, sport), _ep(dst, dport),
                           {"note": "new unity_session_id (Unity restart)",
                            "unity_session": f"{usess:014x}"}, 2)
            u["session"] = usess
            u["tick_hist"].clear()
        elif u["seq_last"] is not None and mseq > u["seq_last"] + 1:
            u["seq_gaps"] += mseq - u["seq_last"] - 1
        u["seq_last"] = mseq
        tick = res.unity_tick
        if tick:
            u["tick_last"] = tick
        pis = self.pi["session"]
        if pis is not None and idn.pi_session_id != pis:
            u["foreign_pi_session"] += 1
        d = res.disposition
        disp = DISPOSITIONS[d] if d < len(DISPOSITIONS) else f"UNKNOWN_{d}"
        self.dispositions[disp] += 1
        sv = res.serve
        if sv:
            self.serve_disp[_name(SERVE_DISP, sv)] += 1
        cid = idn.controller_id
        key = (cid, idn.controller_boot_session, idn.request_sequence)
        st = self.controllers.get(cid)
        if st is not None:
            st.res += 1
            st.res_last_ns = ts_ns
        tx = self.open.get(key)
        rtt = None
        if tx is not None and tx.t_res is None:
            tx.t_res = ts_ns
            c["results_matched"] += 1
            if tx.t_ri is not None:
                rtt = (ts_ns - tx.t_ri) / 1e6
                if st is not None:
                    st.l_rtt.add(rtt)
        elif tx is not None:
            c["results_duplicate"] += 1
        elif key in self.done:
            c["results_late"] += 1      # the Pi had already replied (normally TIMEOUT)
            if self.lim_special.allow(ts_ns):
                self._event({"k": "late", "c": cid, "t": ts_ns // 1_000_000})
        else:
            c["results_unmatched"] += 1
        level = 3 if d == 2 or d == 3 else (2 if d == 0 or d == 4 or d == 5 else 0)
        if (tx is not None and tx.tail) or (level and self.lim_special.allow(ts_ns)):
            f = {"c": cid, "seq": idn.request_sequence, "disposition": disp,
                 "eligible": res.feedback_eligible, "unity_tick": tick,
                 "serve": _name(SERVE_DISP, sv), "unity_session": f"{usess:014x}"}
            if res.contact_id:
                f["contact_id"] = res.contact_id
                f["contact_tick"] = res.contact_tick
            if res.gesture_id:
                f["gesture"] = res.gesture_id
            if rtt is not None:
                f["rtt_ms"] = round(rtt, 3)
            self._tail(ts_ns, "input_result", _ep(src, sport), _ep(dst, dport), f, level)

    # -------------------------------------------------------------- camera
    def _camera(self, ts_ns, src, sport, dst, dport, payload):
        c = self.c
        c["camera_datagrams"] += 1
        cam = self.camera
        env = self.v3.Envelope()
        try:
            env.ParseFromString(payload)
            body = env.WhichOneof("body")
        except Exception:  # noqa: BLE001
            body = None
        cam["ip"] = src
        cam["port"] = sport
        if cam["first_ns"] is None:
            cam["first_ns"] = ts_ns
        cam["last_ns"] = ts_ns
        if body == "skeleton_frame":
            c["camera_frames"] += 1
            sk = env.skeleton_frame
            cam["last_skel_ns"] = ts_ns
            cam["joints"] = len(sk.joints)
            cam["state"] = sk.state
            fid = sk.frame_id
            last = cam["frame_last"]
            new_frame = last is None or fid > last
            if last is not None and fid > last + 1:
                cam["frame_gaps"] += fid - last - 1
            if new_frame:
                cam["frame_last"] = fid
                if cam["last_ia_ns"] is not None:
                    self.cam_ia.add((ts_ns - cam["last_ia_ns"]) / 1e6)
                cam["last_ia_ns"] = ts_ns
                cap = sk.capture
                if cap.value_us and cap.timing_valid:
                    self.cam_owd_dist.add(self.cam_owd.add(ts_ns // 1000, cap.value_us))
                    if sk.processing_complete_us and sk.processing_clock_id == cap.clock_id \
                            and sk.processing_complete_us >= cap.value_us:
                        self.cam_proc.add((sk.processing_complete_us - cap.value_us) / 1000.0)
            if self._tail_misc_allowed("ev_cam", ts_ns, 200_000_000):
                self._event({"k": "cam", "t": ts_ns // 1_000_000})
            if self._tail_misc_allowed("skeleton_frame", ts_ns):
                self._tail(ts_ns, "skeleton_frame", _ep(src, sport), _ep(dst, dport),
                           {"frame": fid, "person": sk.person_id, "joints": len(sk.joints),
                            "state": sk.state, "capture_us": sk.capture.value_us,
                            "image": f"{sk.image_width}x{sk.image_height}"})
        elif body == "frame_status":
            c["camera_status"] += 1
            fs = env.frame_status
            cam["ready"] = fs.camera_ready
            cam["dropped_total"] = fs.frames_dropped_total
            cam["persons"] = list(fs.person_ids)[:8]
            if self._tail_misc_allowed("frame_status", ts_ns):
                self._tail(ts_ns, "frame_status", _ep(src, sport), _ep(dst, dport),
                           {"frame": fs.frame_id, "persons": cam["persons"],
                            "ready": fs.camera_ready, "dropped_total": fs.frames_dropped_total})
        else:
            c["camera_decode_errors"] += 1

    # ----------------------------------------------------------------- tick
    def tick(self, now_ns):
        """Called every 100 ms: eviction, rates, 0.5 s series buckets."""
        c = self.c
        open_ = self.open
        cutoff = now_ns - OPEN_TIMEOUT_NS
        while open_:
            key = next(iter(open_))
            tx = open_[key]
            if tx.t_in >= cutoff:
                break
            del open_[key]
            c["tx_unanswered"] += 1
            st = self.controllers.get(tx.cid)
            if st is not None:
                st.unanswered += 1
            if tx.t_ri is None:
                c["tx_unanswered_not_forwarded"] += 1
            elif tx.t_res is None:
                c["tx_unanswered_no_result"] += 1
        # Rates over ~1 s.
        snap = {"ctrl_in": c["ctrl_datagrams"], "feedback": c["fb_datagrams"],
                "racket_input": c["racket_inputs"], "input_result": c["input_results"],
                "pi_status": c["pi_status"], "camera_frames": c["camera_frames"],
                "camera_datagrams": c["camera_datagrams"], "timeouts": self.outcomes["TIMEOUT"],
                "udp": self.n_udp,
                "results_late": c["results_late"], "ctrl_lost": c["ctrl_lost"],
                "ctrl_reordered": c["ctrl_reordered"]}
        per = {cid: (st.rx, st.ri, st.res, st.fb) for cid, st in self.controllers.items()}
        self.rate_hist.append((now_ns, snap, per))
        old_t, old_snap, old_per = self.rate_hist[0]
        dt = (now_ns - old_t) / 1e9
        if dt > 0.05:
            self.rates = {k: round((v - old_snap.get(k, 0)) / dt, 1) for k, v in snap.items()}
            self.ctrl_rates = {}
            for cid, vals in per.items():
                prev = old_per.get(cid, (0, 0, 0, 0))
                self.ctrl_rates[cid] = tuple(round((a - b) / dt, 1) for a, b in zip(vals, prev))
        # Unity tick rate (frame rate if unity_tick is Unity's frame counter).
        u = self.unity
        if u["tick_last"] is not None:
            u["tick_hist"].append((now_ns, u["tick_last"]))
            (t0, k0), (t1, k1) = u["tick_hist"][0], u["tick_hist"][-1]
            u["tick_rate"] = round((k1 - k0) / ((t1 - t0) / 1e9), 1) if t1 > t0 and k1 >= k0 \
                else None
        # Window pruning + 0.5 s series buckets.
        if now_ns - self.last_bucket_ns >= 500_000_000:
            self.last_bucket_ns = now_ns
            t_ms = now_ns // 1_000_000
            for leg, ser in self.all_series.items():
                values = []
                for st in self.controllers.values():
                    values.extend(st.legs[leg].bucket_values())
                ser.append(series_point(t_ms, values))
            for d in self._all_dists():
                d.close_bucket(t_ms)

    def _all_dists(self):
        yield from self.detail.values()
        for st in self.controllers.values():
            yield from st.legs.values()
            yield st.ia
            yield st.owd_dist
        yield self.cam_ia
        yield self.cam_owd_dist
        yield self.cam_proc

    def take_events(self):
        ev, tail = self.events, self.tail
        self.events, self.tail = [], []
        return ev, tail

    # ------------------------------------------------------------ snapshot
    def _age_ms(self, now_ns, ts):
        return None if ts is None else max(0, (now_ns - ts) // 1_000_000)

    def devices(self, now_ns, expected=None):
        """Device state. expected: {controller_id: {slot, person, hand}} from pi_node."""
        expected = expected or {}
        out = []
        open_per = None
        if len(self.open) <= 5000:
            open_per = collections.Counter(tx.cid for tx in self.open.values())
        ids = sorted(set(self.controllers) | set(expected))
        for cid in ids:
            st = self.controllers.get(cid)
            exp = expected.get(cid)
            age = self._age_ms(now_ns, st.last_ns) if st else None
            if st is None or st.last_ns is None:
                state = "missing"
            elif age <= CONNECTED_S * 1000:
                state = "connected"
            else:
                state = "stale"
            rates = self.ctrl_rates.get(cid, (0, 0, 0, 0))
            d = {"id": cid, "state": state, "age_ms": age, "configured": exp is not None,
                 "config": exp, "expected_hz": CONTROLLER_HZ,
                 "rate": rates[0], "ri_rate": rates[1], "res_rate": rates[2],
                 "fb_rate": rates[3]}
            if st is not None:
                d.update(ip=st.ip, port=st.port, rx=st.rx, ri=st.ri, res=st.res, fb=st.fb,
                         boot=f"{st.boot:014x}" if st.boot is not None else None,
                         slot=st.slot, lost=st.lost, dups=st.dups, reordered=st.reordered,
                         restarts=st.restarts, unanswered=st.unanswered,
                         outcomes=dict(st.outcomes), cues=dict(st.cues),
                         last_outcome=st.last_outcome, quality=st.last_quality,
                         pos_valid=st.pos_valid, serve=st.serve, gesture=st.gesture,
                         grip=st.grip, orientation_valid=st.orientation_valid,
                         saturated=st.saturated, battery_mv=st.battery_mv,
                         fb_age_ms=self._age_ms(now_ns, st.fb_last_ns),
                         res_age_ms=self._age_ms(now_ns, st.res_last_ns),
                         open=open_per.get(cid, 0) if open_per is not None else None)
            out.append(d)
        u = self.unity
        ri_age = self._age_ms(now_ns, u["last_ri_ns"])
        res_age = self._age_ms(now_ns, u["last_res_ns"])
        if u["last_res_ns"] is None:
            ustate = "missing"
        elif res_age <= CONNECTED_S * 1000:
            ustate = "connected"
        else:
            ustate = "stale"
        not_answering = ri_age is not None and ri_age <= CONNECTED_S * 1000 and (
            res_age is None or res_age > CONNECTED_S * 1000)
        unity = {"state": ustate, "not_answering": not_answering, "ip": u["ip"],
                 "port": u["port"], "target_ip": u["target_ip"],
                 "target_port": u["target_port"], "age_ms": res_age, "ri_age_ms": ri_age,
                 "session": f"{u['session']:014x}" if u["session"] else None,
                 "restarts": u["sessions"], "seq_gaps": u["seq_gaps"],
                 "tick_rate": u["tick_rate"], "tick": u["tick_last"],
                 "foreign_pi_session": u["foreign_pi_session"],
                 "rate_in": self.rates.get("racket_input", 0),
                 "rate_out": self.rates.get("input_result", 0)}
        cam = self.camera
        cage = self._age_ms(now_ns, cam["last_ns"])
        cstate = "missing" if cam["last_ns"] is None else (
            "connected" if cage <= CONNECTED_S * 1000 else "stale")
        camera = {"state": cstate, "ip": cam["ip"], "port": cam["port"], "age_ms": cage,
                  "frame_rate": self.rates.get("camera_frames", 0), "expected_hz": CAMERA_HZ,
                  "frames": self.c["camera_frames"], "frame_gaps": cam["frame_gaps"],
                  "ready": cam["ready"], "dropped_total": cam["dropped_total"],
                  "persons": cam["persons"], "joints": cam["joints"],
                  "decode_errors": self.c["camera_decode_errors"]}
        pi = self.pi
        sage = self._age_ms(now_ns, pi["status_ns"])
        pis = {"session": f"{pi['session']:014x}" if pi["session"] else None,
               "restarts": pi["sessions"], "status_age_ms": sage,
               "status_rate": self.rates.get("pi_status", 0), "status_expected_hz": STATUS_HZ,
               "status": pi["status"], "status_baseline": pi["status_baseline"],
               "ri_seq_gaps": pi["ri_seq_gaps"], "fb_seq_gaps": pi["fb_seq_gaps"]}
        return {"controllers": out, "unity": unity, "camera": camera, "pi": pis}

    def counts(self):
        c = self.c
        return {
            "ctrl_datagrams": c["ctrl_datagrams"], "ctrl_decode_errors": c["ctrl_decode_errors"],
            "ctrl_duplicates": c["ctrl_duplicates"], "ctrl_lost": c["ctrl_lost"],
            "ctrl_reordered": c["ctrl_reordered"], "ctrl_restarts": c["ctrl_restarts"],
            "racket_inputs": c["racket_inputs"], "ri_position_valid": c["ri_position_valid"],
            "ri_serve_candidates": c["ri_serve_candidates"], "serve_gestures": c["serve_gestures"],
            "ri_unmatched": c["ri_unmatched"], "pi_status": c["pi_status"],
            "pi_unity_decode_errors": c["pi_unity_decode_errors"],
            "input_results": c["input_results"], "results_matched": c["results_matched"],
            "results_late": c["results_late"], "results_duplicate": c["results_duplicate"],
            "results_unmatched": c["results_unmatched"],
            "unity_decode_errors": c["unity_decode_errors"],
            "feedback": c["fb_datagrams"], "fb_decode_errors": c["fb_decode_errors"],
            "fb_unmatched": c["fb_unmatched"], "fb_duplicate": c["fb_duplicate"],
            "tx_completed": c["tx_completed"], "tx_open": len(self.open),
            "tx_unanswered": c["tx_unanswered"],
            "tx_unanswered_not_forwarded": c["tx_unanswered_not_forwarded"],
            "tx_unanswered_no_result": c["tx_unanswered_no_result"],
            "tx_over_pi_budget": c["tx_over_pi_budget"],
            "tx_over_esp_budget": c["tx_over_esp_budget"],
            "open_evicted_capacity": c["open_evicted_capacity"],
            "camera_datagrams": c["camera_datagrams"], "camera_frames": c["camera_frames"],
            "camera_status": c["camera_status"], "camera_decode_errors": c["camera_decode_errors"],
            "icmp_errors": c["icmp_errors"], "udp_datagrams": self.n_udp,
            "udp_other": c["udp_other"], "events_dropped": c["events_dropped"],
            "tail_dropped": c["tail_dropped"], "detail_out_of_range": c["detail_out_of_range"],
            "outcomes": dict(self.outcomes), "cues": dict(self.cues),
            "dispositions": dict(self.dispositions), "serve": dict(self.serve_disp),
        }

    def alerts(self, now_ns, devices, sysinfo):
        """Who is missing / what is wrong, ordered by severity."""
        out = []
        pi_ip = (sysinfo or {}).get("primary_ip") or "<pi-ip>"
        node = (sysinfo or {}).get("pi_node") or {}
        p = self.ports

        def add(level, text, hint=None):
            out.append({"level": level, "text": text, "hint": hint})

        if sysinfo is not None and not node.get("running"):
            add("error", "pi_node is not running on the Pi",
                "start it: ./run_pi_node.sh <unity-ip> --controller ID:SLOT:PERSON:HAND ...")
        if node.get("running") and node.get("ports_differ"):
            add("warn", "pi_node uses non-default ports; the dashboard decodes ports "
                + ", ".join(f"{k}={v}" for k, v in p.as_dict().items()),
                "restart the dashboard with matching --*-port options")
        for d in devices["controllers"]:
            cid = d["id"]
            if d["state"] == "missing":
                add("error", f"Controller {cid} silent: no controller_input received",
                    f"set APP_RECEIVER_IPV4 = {pi_ip}, port {p.controller}; check Wi-Fi")
            elif d["state"] == "stale":
                add("error", f"Controller {cid} stale: last sample {d['age_ms'] / 1000:.1f} s ago",
                    "controller rebooting, out of range or powered off")
            else:
                if d["rate"] < 0.9 * CONTROLLER_HZ:
                    add("warn", f"Controller {cid} rate {d['rate']:.0f} Hz "
                        f"(expected {CONTROLLER_HZ:.0f} Hz)", "Wi-Fi loss or controller load")
                if not d["configured"] and node.get("running"):
                    add("warn", f"Controller {cid} sends but is not configured in pi_node",
                        f"add --controller {cid}:SLOT:PERSON:HAND (pi_node answers "
                        "INVALID_INPUT otherwise)")
        u = devices["unity"]
        if u["not_answering"]:
            icmp = [i for i in self.icmp if i["orig"].endswith(f":{p.unity}")
                    and now_ns // 1_000_000 - i["t"] < 3000]
            why = f" ({icmp[-1]['kind']} from {icmp[-1]['from']})" if icmp else ""
            add("error", f"Unity not answering: racket_input -> {u['target_ip']}:{u['target_port']}, "
                f"no input_result on UDP {p.pi_unity}{why}",
                "start Unity / fake_unity.py; allow inbound UDP 41050 in the laptop firewall; "
                "check --unity-host")
        elif u["state"] == "missing" and u["ri_age_ms"] is None:
            add("error" if node.get("running") else "warn",
                "No traffic to Unity yet (no racket_input sent)",
                "no controller samples, or pi_node is not running")
        elif u["state"] == "stale":
            add("warn", f"Unity silent for {u['age_ms'] / 1000:.1f} s (no inputs to answer?)", None)
        if self.rates.get("timeouts", 0) > 0:
            add("warn", f"{self.rates['timeouts']:.0f} TIMEOUT replies/s "
                "(Unity result later than the Pi timeout or lost)", None)
        if self.rates.get("ctrl_reordered", 0) > 0:
            add("warn", f"{self.rates['ctrl_reordered']:.0f} controller samples/s arrive out of order",
                "pi_node treats an older request_seq as a repeat and sends no reply: the "
                "ESP32 counts these as timeouts (Wi-Fi reordering)")
        if self.rates.get("results_late", 0) > 0:
            add("warn", f"{self.rates['results_late']:.0f} late input_result/s "
                "(arrived after the Pi replied)", None)
        cam = devices["camera"]
        if cam["state"] == "missing":
            add("info", "Camera not sending (optional)",
                f"camera laptop -> {pi_ip}:{p.camera}")
        elif cam["state"] == "stale" and cam["age_ms"] > 10_000:
            add("info", f"Camera not sending (optional), last datagram {cam['age_ms'] / 1000:.0f} s ago",
                f"camera laptop -> {pi_ip}:{p.camera}")
        elif cam["state"] == "stale":
            add("warn", f"Camera stale: last datagram {cam['age_ms'] / 1000:.1f} s ago "
                "(optional; positions become invalid)", None)
        elif cam["frame_rate"] < 0.8 * CAMERA_HZ:
            add("info", f"Camera {cam['frame_rate']:.0f} frames/s (expected ~{CAMERA_HZ:.0f})",
                None)
        pis = devices["pi"]
        if node.get("running") and (pis["status_age_ms"] is None or pis["status_age_ms"] > 500):
            add("warn", "No pi_status captured from pi_node", "check --unity-host / ports")
        if u["foreign_pi_session"]:
            add("warn", f"{u['foreign_pi_session']} input_result for another Pi session", None)
        cap = (sysinfo or {}).get("capture") or {}
        if cap.get("error"):
            add("error", f"Packet capture failed: {cap['error']}", "run as root (CAP_NET_RAW)")
        elif cap.get("drops"):
            add("warn", f"Capture dropped {cap['drops']} packets (kernel buffer)",
                "dashboard overloaded; numbers incomplete")
        order = {"error": 0, "warn": 1, "info": 2}
        out.sort(key=lambda a: order[a["level"]])
        if not any(a["level"] in ("error", "warn") for a in out):
            out.insert(0, {"level": "ok", "text": "All required devices connected and answering",
                           "hint": None})
        return out

    def stats(self, now_ns):
        """Heavy part (percentiles, histograms, recent series points); ~1 Hz."""
        legs = {}
        runs = {leg: [] for leg in LEGS}
        for cid, st in self.controllers.items():
            per = legs[str(cid)] = {}
            for k, d in st.legs.items():
                vals = sorted(d.wv)
                runs[k].append(vals)
                per[k] = d.summary(vals=vals)
        # Merging sorted runs is nearly linear in timsort.
        legs["all"] = {k: Dist.merged((st.legs[k] for st in self.controllers.values()),
                                      with_window=False).summary(
                           vals=sorted(itertools.chain.from_iterable(runs[k])))
                       for k in LEGS}
        detail = {"all": {k: d.summary(with_hist=False) for k, d in self.detail.items()}}
        link = {}
        for cid, st in self.controllers.items():
            ia = st.ia.summary()
            jitter = None
            vals = st.ia.wv
            n = len(vals)
            if n > 1:
                m = sum(vals) / n
                jitter = round(math.sqrt(max(0.0, (sum(v * v for v in vals) - n * m * m)
                                             / (n - 1))), 3)
            link[str(cid)] = {"ia": ia, "jitter_sd_ms": jitter,
                              "owd": st.owd_dist.summary(),
                              "drift_ppm": st.owd.drift_ppm(), "owd_resets": st.owd.resets,
                              "lost": st.lost, "dups": st.dups, "reordered": st.reordered,
                              "restarts": st.restarts,
                              "loss_pct": round(100.0 * st.lost / (st.highest or 1), 3)
                              if st.highest else 0.0}
        camera = {"ia": self.cam_ia.summary(), "owd": self.cam_owd_dist.summary(),
                  "drift_ppm": self.cam_owd.drift_ppm(), "proc": self.cam_proc.summary()}
        return {"legs": legs, "detail": detail, "link": link, "camera": camera,
                "series": self.series(last=6)}

    def leg_all(self, leg):
        """All-controllers distribution of one leg (merged on demand)."""
        return Dist.merged(st.legs[leg] for st in self.controllers.values())

    def series(self, last=None):
        def pts(d):
            s = d.series
            return list(s)[-last:] if last else list(s)
        out = {"all": {k: (list(s)[-last:] if last else list(s))
                       for k, s in self.all_series.items()}}
        for cid, st in self.controllers.items():
            out[str(cid)] = {k: pts(d) for k, d in st.legs.items()}
            out[str(cid)]["ia"] = pts(st.ia)
            out[str(cid)]["owd"] = pts(st.owd_dist)
        out["camera"] = {"ia": pts(self.cam_ia), "owd": pts(self.cam_owd_dist)}
        return out

    def export(self, now_ns):
        legs = {"all": {k: self.leg_all(k).export() for k in LEGS}}
        detail = {"all": {k: d.export() for k, d in self.detail.items()}}
        for cid, st in self.controllers.items():
            legs[str(cid)] = {k: d.export() for k, d in st.legs.items()}
            legs[str(cid)]["interarrival"] = st.ia.export()
            legs[str(cid)]["owd_relative"] = st.owd_dist.export()
        legs["camera"] = {"interarrival": self.cam_ia.export(),
                          "owd_relative": self.cam_owd_dist.export(),
                          "processing": self.cam_proc.export()}
        return {"legs": legs, "detail": detail, "counts": self.counts(),
                "icmp": list(self.icmp)}
