#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Unit checks of the dashboard's correlation, timing math, BPF filter and
packet parsing with synthetic packets (no root, no network).

Usage: python tools/pi_dashboard/test_analysis.py   (needs protobuf + grpcio-tools
or pre-generated code in tools/pi_dashboard/generated)
"""

import os
import pathlib
import random
import socket
import struct
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

import analysis  # noqa: E402
import capture  # noqa: E402
import proto_loader  # noqa: E402

V3, V4 = proto_loader.load()
MS = 1_000_000
T0 = 1_800_000_000 * 1_000_000_000   # some realtime epoch in ns
PI, CTRL, UNITY = "10.0.0.2", "10.0.0.11", "10.0.0.90"


def ctrl_input(cid, session, seq, src_us=None):
    env = V3.Envelope(major=0, minor=3, sender_id=cid, sender_session_id=session,
                      message_seq=seq, clock_id=1)
    ci = env.controller_input
    ci.transaction.controller_id = cid
    ci.transaction.session_id = session
    ci.transaction.request_seq = seq
    ci.sample_id = seq
    ci.t0_us = src_us or seq * 5000
    ci.capture.value_us = src_us or seq * 5000
    ci.capture.timing_valid = True
    return env.SerializeToString()


def boot7(session):
    # Same mapping as pi_node boot_id(): the first seven bytes, big-endian.
    value = 0
    for b in session[:7]:
        value = (value << 8) | b
    return value


def racket_input(cid, session, seq, pi_session=0x1234, msg_seq=1, cap_pi_us=0, fus_pi_us=0,
                 serve=False, gesture=0):
    env = V4.Envelope(major=0, minor=4, sender_session_id=pi_session, message_seq=msg_seq)
    ri = env.racket_input
    idn = ri.identity
    idn.pi_session_id = pi_session
    idn.controller_id = cid
    idn.controller_boot_session = boot7(session)
    idn.request_sequence = seq
    idn.sample_id = seq
    idn.player_slot = cid
    ri.capture_pi_us = cap_pi_us
    ri.fusion_pi_us = fus_pi_us
    ri.serve_candidate = serve
    ri.gesture_id = gesture
    return env.SerializeToString()


def input_result(cid, session, seq, disposition=1, pi_session=0x1234, unity_session=0x77,
                 msg_seq=1, contact_id=0):
    env = V4.Envelope(major=0, minor=4, sender_session_id=unity_session, message_seq=msg_seq)
    res = env.input_result
    idn = res.identity
    idn.pi_session_id = pi_session
    idn.controller_id = cid
    idn.controller_boot_session = boot7(session)
    idn.request_sequence = seq
    idn.sample_id = seq
    res.unity_session_id = unity_session
    res.unity_tick = msg_seq
    res.disposition = disposition
    if contact_id:
        res.contact_id = contact_id
        res.contact_tick = msg_seq
        res.feedback_eligible = True
    return env.SerializeToString()


def feedback(cid, session, seq, outcome=2, msg_seq=1, cue=0, sent_us=0):
    env = V3.Envelope(major=0, minor=3, sender_id=100, message_seq=msg_seq, sent_time_us=sent_us)
    fb = env.feedback_result
    fb.transaction.controller_id = cid
    fb.transaction.session_id = session
    fb.transaction.request_seq = seq
    fb.outcome = outcome
    fb.committed = outcome in (1, 2)
    if cue:
        fb.cue.kind = cue
        fb.cue.cue_id = 99
        fb.cue.electrical_eligible = True
    return env.SerializeToString()


class Feeder:
    def __init__(self):
        self.an = analysis.Analyzer(V3, V4)
        self.an.reset_all(T0)
        self.fb_seq = 0
        self.ri_seq = 0
        self.res_seq = 0

    def ctrl(self, t_ms, cid, session, seq, **kw):
        self.an.handle(T0 + int(t_ms * MS), CTRL, 41001, PI, 41000,
                       ctrl_input(cid, session, seq, **kw))

    def ri(self, t_ms, cid, session, seq, **kw):
        self.ri_seq += 1
        self.an.handle(T0 + int(t_ms * MS), PI, 41051, UNITY, 41050,
                       racket_input(cid, session, seq, msg_seq=self.ri_seq, **kw))

    def res(self, t_ms, cid, session, seq, **kw):
        self.res_seq += 1
        self.an.handle(T0 + int(t_ms * MS), UNITY, 41050, PI, 41051,
                       input_result(cid, session, seq, msg_seq=self.res_seq, **kw))

    def fb(self, t_ms, cid, session, seq, **kw):
        self.fb_seq += 1
        self.an.handle(T0 + int(t_ms * MS), PI, 41000, CTRL, 41001,
                       feedback(cid, session, seq, msg_seq=self.fb_seq, **kw))


S1 = bytes(range(1, 17))
S2 = bytes(range(101, 117))


class LegTests(unittest.TestCase):
    def test_four_legs_exact(self):
        f = Feeder()
        f.ctrl(0.0, 1, S1, 1)
        f.ri(0.3, 1, S1, 1)
        f.res(1.3, 1, S1, 1)
        f.fb(1.5, 1, S1, 1)
        legs = {k: f.an.leg_all(k) for k in analysis.LEGS}
        self.assertAlmostEqual(legs["pi_in"].vmax, 0.3, places=6)
        self.assertAlmostEqual(legs["unity_rtt"].vmax, 1.0, places=6)
        self.assertAlmostEqual(legs["pi_out"].vmax, 0.2, places=6)
        self.assertAlmostEqual(legs["total"].vmax, 1.5, places=6)
        self.assertEqual(f.an.c["tx_completed"], 1)
        self.assertEqual(len(f.an.open), 0)
        self.assertEqual(f.an.outcomes["MISS"], 1)
        st = f.an.controllers[1]
        self.assertAlmostEqual(st.legs["total"].vmax, 1.5, places=6)
        ev = [e for e in f.an.events if e["k"] == "tx"]
        self.assertEqual(ev[0]["d"], [0.3, 1.0, 0.2, 1.5])

    def test_boot_session_mapping_matches_pi_node(self):
        f = Feeder()
        f.ctrl(0, 7, S2, 5)
        self.assertEqual(f.an.controllers[7].boot, int.from_bytes(S2[:7], "big"))
        f.ri(0.1, 7, S2, 5)
        self.assertEqual(f.an.c["ri_unmatched"], 0)

    def test_timeout_then_late_result(self):
        f = Feeder()
        f.ctrl(0, 1, S1, 1)
        f.ri(0.2, 1, S1, 1)
        f.fb(40.2, 1, S1, 1, outcome=7)       # TIMEOUT
        f.res(45.0, 1, S1, 1)                 # arrives after the Pi replied
        self.assertEqual(f.an.c["results_late"], 1)
        self.assertEqual(f.an.c["results_unmatched"], 0)
        self.assertEqual(f.an.leg_all("unity_rtt").n, 0)
        self.assertEqual(f.an.leg_all("pi_out").n, 0)
        self.assertAlmostEqual(f.an.leg_all("total").vmax, 40.2, places=6)
        self.assertEqual(f.an.outcomes["TIMEOUT"], 1)
        self.assertEqual(f.an.leg_all("total").over_pi, 1)

    def test_unmatched_and_duplicate_results(self):
        f = Feeder()
        f.res(0, 3, S1, 99)
        self.assertEqual(f.an.c["results_unmatched"], 1)
        f.ctrl(1, 1, S1, 1)
        f.ri(1.1, 1, S1, 1)
        f.res(2, 1, S1, 1)
        f.res(2.5, 1, S1, 1)
        self.assertEqual(f.an.c["results_duplicate"], 1)
        self.assertEqual(f.an.c["results_matched"], 1)

    def test_hit_cue_counts_and_special_event(self):
        f = Feeder()
        f.an.next_tx_sample = 1 << 80   # no sampled events: only specials
        f.ctrl(0, 1, S1, 1)
        f.ri(0.2, 1, S1, 1)
        f.res(1.0, 1, S1, 1, disposition=2, contact_id=1)
        f.fb(1.2, 1, S1, 1, outcome=1, cue=1)
        self.assertEqual(f.an.cues["HIT eligible"], 1)
        self.assertEqual(f.an.dispositions["HIT"], 1)
        ev = [e for e in f.an.events if e["k"] == "tx"]
        self.assertEqual(len(ev), 1)
        self.assertEqual(ev[0]["cue"], "HIT")


class SequenceTests(unittest.TestCase):
    def test_gap_reorder_duplicate_restart(self):
        f = Feeder()
        for i, seq in enumerate((1, 2, 5)):
            f.ctrl(i * 5, 1, S1, seq)
        st = f.an.controllers[1]
        self.assertEqual(st.lost, 2)
        f.ctrl(16, 1, S1, 3)        # late arrival fills one gap
        self.assertEqual(st.lost, 1)
        self.assertEqual(st.reordered, 1)
        f.ctrl(17, 1, S1, 5)        # repeat of the highest key
        f.ctrl(18, 1, S1, 3)        # repeat of a reordered key
        self.assertEqual(st.dups, 2)
        self.assertEqual(len(f.an.open), 4)  # 1, 2, 5, 3 open; repeats not added
        f.ctrl(20, 1, S2, 1)        # new boot session = controller reboot
        self.assertEqual(st.restarts, 1)
        self.assertEqual(st.lost, 1)          # loss of the old session stays counted
        f.ctrl(25, 1, S2, 2)
        self.assertEqual(st.lost, 1)

    def test_interarrival_and_eviction(self):
        f = Feeder()
        for seq in range(1, 11):
            f.ctrl(seq * 5.0, 1, S1, seq)
        st = f.an.controllers[1]
        self.assertEqual(st.ia.n, 9)
        self.assertAlmostEqual(st.ia.vmin, 5.0, places=6)
        self.assertAlmostEqual(st.ia.vmax, 5.0, places=6)
        f.an.tick(T0 + 3000 * MS)
        self.assertEqual(f.an.c["tx_unanswered"], 10)
        self.assertEqual(f.an.c["tx_unanswered_not_forwarded"], 10)
        self.assertEqual(st.unanswered, 10)
        self.assertEqual(len(f.an.open), 0)


class DistTests(unittest.TestCase):
    def test_percentiles_exact_recent_and_binned_all(self):
        d = analysis.Dist()
        values = list(range(1, 101))
        random.Random(1).shuffle(values)
        for v in values:
            d.add(float(v))
        s = d.summary()
        self.assertEqual(s["recent"]["p50"], 50.0)
        self.assertEqual(s["recent"]["p95"], 95.0)
        self.assertEqual(s["recent"]["p99"], 99.0)
        self.assertEqual(s["recent"]["max"], 100.0)
        self.assertEqual(s["recent"]["over_pi"], 60)
        self.assertEqual(s["recent"]["over_esp"], 50)
        # All-time percentiles come from a 40-bins-per-decade histogram: <= 6 % error.
        for p, exact in ((50, 50), (95, 95), (99, 99)):
            self.assertLess(abs(s["all"][f"p{p}"] - exact) / exact, 0.06)
        self.assertEqual(sum(s["hist"]["c"]), 100)

    def test_merged_scope_and_window_histogram(self):
        a, b = analysis.Dist(), analysis.Dist()
        for v in range(1, 51):
            a.add(float(v))
        for v in range(51, 101):
            b.add(float(v))
        m = analysis.Dist.merged([a, b])
        s = m.summary()
        self.assertEqual((s["recent"]["n"], s["recent"]["p50"], s["recent"]["p99"]), (100, 50.0, 99.0))
        self.assertEqual((s["all"]["n"], s["all"]["min"], s["all"]["max"]), (100, 1.0, 100.0))
        # The window histogram (bisection) equals the incremental all-time histogram.
        h = s["hist"]
        self.assertEqual(h["c"], m.hist[h["b0"]:h["b0"] + len(h["c"])])
        self.assertEqual(sum(h["c"]), 100)
        self.assertEqual(analysis.Dist.merged([]).summary()["all"]["min"], None)

    def test_window_buckets(self):
        d = analysis.Dist()
        d.add(1.0)
        for i in range(analysis.WINDOW_BUCKETS):
            d.close_bucket(i)
        self.assertEqual(d.summary()["recent"]["n"], 1)     # still inside 10 s
        d.add(2.0)
        d.add(3.0)
        self.assertEqual(d.bucket_values(), [2.0, 3.0])
        d.close_bucket(99)                                   # first bucket leaves
        s = d.summary()
        self.assertEqual((s["recent"]["n"], s["recent"]["min"]), (2, 2.0))
        self.assertEqual(sum(s["hist"]["c"]), 2)
        self.assertEqual(d.n, 3)
        self.assertEqual(d.series[-1], (99, 2.0, 3.0, 3.0, 2))


class OwdTests(unittest.TestCase):
    def test_drift_and_relative_delay(self):
        tr = analysis.OwdTracker()
        rnd = random.Random(2)
        drift_ppm = 50.0
        rel = []
        for i in range(200 * 40):                      # 40 s at 200 Hz
            src_us = 10_000_000 + i * 5000
            true_t = src_us * (1 + drift_ppm / 1e6)    # receiver clock runs fast
            delay = 2000 + (rnd.random() ** 4) * 8000  # >= 2 ms, heavy tail
            arrival_us = int(true_t + delay) + 5_000_000_000
            rel.append(tr.add(arrival_us, src_us))
        self.assertIsNotNone(tr.drift_ppm())
        self.assertLess(abs(tr.drift_ppm() - drift_ppm), 3.0)
        late = sorted(rel[-2000:])
        self.assertLess(late[0], 0.3)                  # ~0 = fastest packet
        self.assertLess(abs(late[-1] - 8.0), 1.0)      # max extra delay ~8 ms

    def test_clock_jump_resets(self):
        tr = analysis.OwdTracker()
        for i in range(2000):
            tr.add(1_000_000_000 + i * 5000, i * 5000)
        tr.add(1_000_000_000 + 2001 * 5000, 999_000_000_000)
        self.assertEqual(tr.resets, 1)


class DetailTests(unittest.TestCase):
    def test_pi_internal_detail_legs(self):
        f = Feeder()
        f.an.mono_to_real_ns = T0 - 1_000_000_000        # monotonic 1 s == T0
        cap_us = 1_000_000 + 100      # pi_node recvfrom 0.1 ms after kernel arrival
        fus_us = 1_000_000 + 150
        # Detail legs are sampled for one in four transactions (request_seq % 4 == 0).
        f.ctrl(0, 1, S1, 4)
        f.ri(0.4, 1, S1, 4, cap_pi_us=cap_us, fus_pi_us=fus_us)
        f.res(1.4, 1, S1, 4)
        f.fb(1.7, 1, S1, 4, sent_us=1_000_000 + 1650)
        f.ctrl(5, 1, S1, 5)
        f.ri(5.4, 1, S1, 5, cap_pi_us=cap_us + 5000, fus_pi_us=fus_us + 5000)
        det = f.an.detail
        self.assertEqual(f.an.c["detail_out_of_range"], 0)
        self.assertAlmostEqual(det["pi_wake"].vmax, 0.1, places=6)
        self.assertAlmostEqual(det["pi_fuse"].vmax, 0.05, places=6)
        self.assertAlmostEqual(det["pi_send"].vmax, 0.25, places=6)
        self.assertAlmostEqual(det["out_proc"].vmax, 0.25, places=6)
        self.assertAlmostEqual(det["out_send"].vmax, 0.05, places=6)
        self.assertEqual(det["pi_wake"].n, 1)


class SnapshotTests(unittest.TestCase):
    def test_devices_alerts_and_stats_serializable(self):
        import json
        f = Feeder()
        for seq in range(1, 201):
            t = seq * 5.0
            f.ctrl(t, 1, S1, seq)
            f.ri(t + 0.3, 1, S1, seq)
            f.res(t + 1.3, 1, S1, seq)
            f.fb(t + 1.5, 1, S1, seq)
            if seq % 20 == 0:
                f.an.tick(T0 + int(t * MS))
        now = T0 + 1002 * MS
        f.an.tick(now)
        dev = f.an.devices(now, {1: {"slot": 1}, 2: {"slot": 2}})
        states = {d["id"]: d["state"] for d in dev["controllers"]}
        self.assertEqual(states, {1: "connected", 2: "missing"})
        self.assertAlmostEqual(dev["controllers"][0]["rate"], 200.0, delta=10)
        self.assertEqual(dev["unity"]["state"], "connected")
        alerts = f.an.alerts(now, dev, {"pi_node": {"running": True}, "primary_ip": PI})
        texts = " | ".join(a["text"] for a in alerts)
        self.assertIn("Controller 2 silent", texts)
        self.assertIn("Camera not sending (optional)", texts)
        stats = f.an.stats(now)
        self.assertEqual(stats["legs"]["all"]["total"]["recent"]["n"], 200)
        self.assertEqual(stats["legs"]["all"]["total"]["recent"]["p99"], 1.5)
        json.dumps(stats)
        json.dumps(f.an.export(now))
        json.dumps(f.an.counts())
        f.an.reset_stats(now)
        self.assertEqual(f.an.leg_all("total").n, 0)
        self.assertEqual(f.an.controllers[1].ip, CTRL)

    def test_unity_not_answering_alert(self):
        f = Feeder()
        for seq in range(1, 50):
            f.ctrl(seq * 5.0, 1, S1, seq)
            f.ri(seq * 5.0 + 0.3, 1, S1, seq)
        now = T0 + 250 * MS
        f.an.tick(now)
        dev = f.an.devices(now, {1: {}})
        self.assertTrue(dev["unity"]["not_answering"])
        f.an.handle_icmp(now, UNITY, PI, 3, 3, PI, UNITY, 41051, 41050)
        alerts = f.an.alerts(now, dev, {"pi_node": {"running": True}})
        self.assertIn("Unity not answering", alerts[0]["text"])
        self.assertIn("port unreachable", alerts[0]["text"])


# ---------------------------------------------------------------- capture
def bpf_run(prog, pkt, proto=0x0800, pkttype=0, hatype=1):
    """Minimal classic-BPF interpreter for the opcodes the filter uses."""
    insns = [struct.unpack_from("HBBI", prog, i) for i in range(0, len(prog), 8)]
    a = x = pc = 0
    while True:
        code, jt, jf, k = insns[pc]
        if code == capture.RET_K:
            return k
        if code == capture.LD_H_ABS and k == capture.SKF_AD_PROTOCOL:
            a = proto
        elif code == capture.LD_B_ABS and k == capture.SKF_AD_PKTTYPE:
            a = pkttype
        elif code == capture.LD_H_ABS and k == capture.SKF_AD_HATYPE:
            a = hatype
        elif code == capture.LD_B_ABS:
            a = pkt[k]
        elif code == capture.LD_H_ABS:
            a = (pkt[k] << 8) | pkt[k + 1]
        elif code == capture.LD_H_IND:
            a = (pkt[x + k] << 8) | pkt[x + k + 1]
        elif code == capture.LD_B_IND:
            a = pkt[x + k]
        elif code == capture.LDX_B_MSH:
            x = 4 * (pkt[k] & 0x0F)
        elif code == capture.JEQ_K:
            pc += jt if a == k else jf
        elif code == capture.JSET_K:
            pc += jt if a & k else jf
        else:
            raise AssertionError(f"unexpected opcode {code}")
        pc += 1


def ipv4(proto, src, dst, payload, frag=0):
    total = 20 + len(payload)
    hdr = struct.pack("!BBHHHBBH4s4s", 0x45, 0, total, 1, frag, 64, proto, 0,
                      socket.inet_aton(src), socket.inet_aton(dst))
    return hdr + payload


def udp(src, sport, dst, dport, payload, frag=0):
    return ipv4(17, src, dst, struct.pack("!HHHH", sport, dport, 8 + len(payload), 0) + payload,
                frag)


class CaptureTests(unittest.TestCase):
    PORTS = (41000, 41020, 41050, 41051)

    def test_bpf_filter(self):
        prog, _ = capture.build_filter(self.PORTS)
        self.assertTrue(bpf_run(prog, udp(CTRL, 41001, PI, 41000, b"x")))
        self.assertTrue(bpf_run(prog, udp(PI, 41000, CTRL, 41001, b"x")))
        self.assertTrue(bpf_run(prog, udp(PI, 41051, UNITY, 41050, b"x")))
        self.assertTrue(bpf_run(prog, udp(UNITY, 50000, PI, 41051, b"x")))
        self.assertTrue(bpf_run(prog, udp("10.0.0.5", 50000, PI, 41020, b"x")))
        self.assertFalse(bpf_run(prog, udp(CTRL, 22, PI, 50000, b"x")))
        self.assertFalse(bpf_run(prog, udp(CTRL, 41001, PI, 41000, b"x", frag=0x2000)))  # MF
        self.assertFalse(bpf_run(prog, udp(CTRL, 41001, PI, 41000, b"x", frag=0x0010)))
        self.assertTrue(bpf_run(prog, udp(CTRL, 41001, PI, 41000, b"x", frag=0x4000)))  # DF
        self.assertFalse(bpf_run(prog, ipv4(6, CTRL, PI, bytes(20))))                   # TCP
        icmp_unreach = bytes([3, 3, 0, 0, 0, 0, 0, 0]) + udp(PI, 41051, UNITY, 41050, b"")
        self.assertTrue(bpf_run(prog, ipv4(1, UNITY, PI, icmp_unreach)))
        self.assertFalse(bpf_run(prog, ipv4(1, UNITY, PI, bytes([8, 0]) + bytes(6))))  # ping
        self.assertFalse(bpf_run(prog, udp(CTRL, 41001, PI, 41000, b"x"), proto=0x0806))  # ARP
        lo = udp(PI, 41051, PI, 41050, b"x")
        self.assertFalse(bpf_run(prog, lo, pkttype=capture.PACKET_OUTGOING,
                                 hatype=capture.ARPHRD_LOOPBACK))   # lo TX copy
        self.assertTrue(bpf_run(prog, lo, pkttype=0, hatype=capture.ARPHRD_LOOPBACK))
        self.assertTrue(bpf_run(prog, udp(PI, 41000, CTRL, 41001, b"x"),
                                pkttype=capture.PACKET_OUTGOING))       # eth0 TX

    def _capture(self, packets):
        cap = object.__new__(capture.Capture)
        cap.ports = frozenset(self.PORTS)
        cap.packets = cap.skipped_loopback_out = cap.truncated = 0
        cap.ts_fallback = cap.malformed = cap.drops = cap.kernel_packets = 0
        cap.ifaces = {}
        cap._ifnames = {}
        cap.ring = None
        cap._ip_cache = {}
        cap._cmsg = socket.CMSG_SPACE(16)

        class FakeSock:
            def recvmsg(self, size, anc):
                if not packets:
                    raise socket.timeout
                data, ifname, pkttype, hatype, ts = packets.pop(0)
                cmsg = [(socket.SOL_SOCKET, capture.SO_TIMESTAMPNS,
                         struct.pack("qq", ts // 1_000_000_000, ts % 1_000_000_000))]
                return data, cmsg, 0, (ifname, 0x0800, pkttype, hatype, b"")
        cap.sock = FakeSock()
        return cap

    def test_parse_and_loopback_dedup(self):
        ts = T0 + 123456789
        pkt = udp(CTRL, 41001, PI, 41000, b"hello") + b"\0" * 6   # Ethernet padding
        lo = udp(PI, 41051, PI, 41050, b"local")
        icmp = ipv4(1, UNITY, PI, bytes([3, 3, 0, 0, 0, 0, 0, 0]) +
                    udp(PI, 41051, UNITY, 41050, b"zz"))
        cap = self._capture([
            (pkt, "eth0", 0, 1, ts),
            (lo, "lo", capture.PACKET_OUTGOING, capture.ARPHRD_LOOPBACK, ts),
            (lo, "lo", 0, capture.ARPHRD_LOOPBACK, ts + 1000),
            (icmp, "eth0", 0, 1, ts + 2000),
        ])
        got, icmps = [], []
        while cap.poll(lambda *a: got.append(a), lambda *a: icmps.append(a)):
            pass
        self.assertEqual(got[0], (ts, CTRL, 41001, PI, 41000, b"hello"))
        self.assertEqual(got[1], (ts + 1000, PI, 41051, PI, 41050, b"local"))
        self.assertEqual(len(got), 2)
        self.assertEqual(cap.skipped_loopback_out, 1)
        self.assertEqual(icmps[0], (ts + 2000, UNITY, PI, 3, 3, PI, UNITY, 41051, 41050))


if __name__ == "__main__":
    os.environ.setdefault("PYTHONHASHSEED", "0")
    unittest.main(verbosity=2)
