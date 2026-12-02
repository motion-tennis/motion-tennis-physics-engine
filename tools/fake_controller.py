#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Fake ESP32 controller(s): motion.v03 controller_input at 200 Hz to the Pi.

Behaves like the controller firmware (motion-tennis-controller
evaluation/esp32s3-zero/zero_blink): one Envelope{controller_input} per sample
and UDP datagram, a random 16-byte boot session, request_seq == sample_id, a
local 50 ms transaction expiry and one expected feedback_result per sample to
the sending port. Replies are validated like the firmware does (version,
controller ID, boot session, committed only for HIT/MISS).

The simulated motion is a small swing about the sensor z axis; with
--serve-every the racket (sensor x axis) is raised to 80 degrees and held, so
the Pi's placeholder serve detector can fire. Gravity is consistent with the
simulated orientation.

Prints per second and at the end: rate, RTT p50/p99/max (from send to valid
reply, local clock), timeouts (no valid reply within 50 ms), late, duplicate,
unknown and invalid replies, outcomes and cue counts.

Usage: python tools/fake_controller.py [--pi-host 127.0.0.1] [--pi-port 41000]
           [--ids 1,2] [--rate 200] [--local-port 41001] [--serve-every S]
           [--duplicate-rate P] [--duration-s S] [--journal file.csv] [--quiet]
"""

import argparse
import collections
import math
import os
import random
import select
import signal
import socket
import sys
import time

import motion_proto

EXPIRY_S = 0.050
G = 9.80665


class Controller:
    def __init__(self, pb, controller_id, local_port, duplicate_rate=0.0):
        self.pb = pb
        self.id = controller_id
        self.session = os.urandom(16)
        self.seq = 0
        self.duplicate_rate = duplicate_rate
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", local_port))
        self.sock.setblocking(False)
        self.pending = {}          # request_seq -> send time
        self.expired = {}          # request_seq -> send time (bounded history)
        self.completed = set()
        self.rtts = []
        self.window_rtts = []
        self.cue_ids = set()
        self.stats = collections.Counter()
        self.outcomes = collections.Counter()
        self.journal = []

    def send(self, pi, angle, rate_z):
        pb = self.pb
        self.seq += 1
        now = time.monotonic()
        t_us = int(now * 1e6)
        env = pb.Envelope(major=0, minor=3, sender_id=self.id, sender_session_id=self.session,
                          message_seq=self.seq, clock_id=1, run_id=bytes(16))
        ci = env.controller_input
        ci.transaction.controller_id = self.id
        ci.transaction.session_id = self.session
        ci.transaction.request_seq = self.seq
        ci.t0_us = t_us
        ci.sample_id = self.seq
        ci.capture.value_us = t_us
        ci.capture.clock_id = 1
        ci.capture.kind = pb.DRIVER_FRAME
        ci.capture.uncertainty_us = 5000
        ci.capture.timing_valid = True
        # Sensor rotated by `angle` about its z axis: up = (sin a, cos a, 0).
        ci.specific_force_m_s2.x = G * math.sin(angle)
        ci.specific_force_m_s2.y = G * math.cos(angle)
        ci.specific_force_m_s2.z = 0.0
        ci.angular_velocity_rad_s.z = rate_z
        env.sent_time_us = int(time.monotonic() * 1e6)
        self.pending[self.seq] = now
        data = env.SerializeToString()
        self.sock.sendto(data, pi)
        self.stats["sent"] += 1
        if self.duplicate_rate > 0 and random.random() < self.duplicate_rate:
            # Network-style duplicate: the Pi must not answer it a second time.
            self.sock.sendto(data, pi)
            self.stats["duplicates_sent"] += 1

    def expire(self, now):
        for seq, t0 in list(self.pending.items()):
            if now - t0 > EXPIRY_S:
                del self.pending[seq]
                self.expired[seq] = t0
                self.stats["timeouts"] += 1
                self.journal.append((self.id, seq, t0, None, "LOCAL_TIMEOUT", "", 0, 0))
        while len(self.expired) > 4096:
            self.expired.pop(next(iter(self.expired)))

    def receive(self):
        pb = self.pb
        while True:
            try:
                data = self.sock.recv(2048)
            except BlockingIOError:
                return
            now = time.monotonic()
            env = pb.Envelope()
            try:
                env.ParseFromString(data)
            except Exception:  # noqa: BLE001 - firmware: -EBADMSG
                self.stats["invalid"] += 1
                continue
            if (env.major, env.minor) != (0, 3) or env.WhichOneof("body") != "feedback_result":
                self.stats["invalid"] += 1
                continue
            if env.SerializeToString(deterministic=True) != data:
                self.stats["not_canonical"] += 1
            fb = env.feedback_result
            tr = fb.transaction
            if tr.controller_id != self.id or tr.session_id != self.session:
                self.stats["wrong_session"] += 1
                continue
            if fb.committed != (fb.outcome in (pb.HIT, pb.MISS)):
                self.stats["invalid"] += 1
                continue
            seq = tr.request_seq
            if seq in self.pending:
                t0 = self.pending.pop(seq)
            elif seq in self.completed:
                self.stats["duplicate"] += 1
                continue
            elif seq in self.expired:
                self.stats["late"] += 1
                if fb.cue.electrical_eligible:
                    self.stats["late_cue_suppressed"] += 1
                continue
            else:
                self.stats["unknown"] += 1
                continue
            self.completed.add(seq)
            if len(self.completed) > 4096:
                self.completed = {s for s in self.completed if s > seq - 2048}
            rtt_ms = (now - t0) * 1e3
            self.rtts.append(rtt_ms)
            self.window_rtts.append(rtt_ms)
            self.stats["matched"] += 1
            outcome = pb.Outcome.Name(fb.outcome)
            self.outcomes[outcome] += 1
            cue = ""
            if fb.HasField("cue") and fb.cue.kind != pb.CUE_NONE:
                cue = pb.CueKind.Name(fb.cue.kind).removeprefix("CUE_")
                if fb.cue.electrical_eligible:
                    if fb.cue.cue_id in self.cue_ids:
                        self.stats["duplicate_cue_suppressed"] += 1
                    else:
                        self.cue_ids.add(fb.cue.cue_id)
                        self.stats["cue_" + cue] += 1
                        print(f"  controller {self.id}: {cue} cue {fb.cue.cue_id} request {seq} "
                              f"rtt {rtt_ms:.1f} ms", flush=True)
            self.journal.append((self.id, seq, t0, now, outcome, cue, fb.cue.cue_id,
                                 int(fb.cue.electrical_eligible)))


def rtt_text(values):
    values = sorted(values)
    if not values:
        return "rtt -"
    p = motion_proto.percentile
    return f"rtt p50 {p(values, 50):.2f} p99 {p(values, 99):.2f} max {values[-1]:.2f} ms"


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--pi-host", default="127.0.0.1")
    parser.add_argument("--pi-port", type=int, default=41000)
    parser.add_argument("--ids", default="1", help="comma-separated controller IDs (default 1)")
    parser.add_argument("--rate", type=float, default=200.0, help="samples/s per controller")
    parser.add_argument("--local-port", type=int, default=41001,
                        help="local port of the first controller; +1 per further ID (0 = any)")
    parser.add_argument("--serve-every", type=float, default=0.0, metavar="S",
                        help="raise the racket for a serve every S seconds")
    parser.add_argument("--duplicate-rate", type=float, default=0.0, metavar="P",
                        help="send this fraction of datagrams twice (tests Pi deduplication)")
    parser.add_argument("--duration-s", type=float, default=0.0)
    parser.add_argument("--journal", help="CSV with one row per sample")
    parser.add_argument("--quiet", action="store_true", help="only the final summary")
    args = parser.parse_args()

    pb, _ = motion_proto.load()
    pi = (args.pi_host, args.pi_port)
    ids = [int(x) for x in args.ids.split(",")]
    controllers = [Controller(pb, cid, args.local_port + i if args.local_port else 0,
                              args.duplicate_rate)
                   for i, cid in enumerate(ids)]
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt))
    print(f"fake_controller: ids {ids} at {args.rate:g} Hz -> {pi[0]}:{pi[1]}", flush=True)

    period = 1.0 / args.rate
    start = time.monotonic()
    next_send = start
    next_print = start + 1.0
    angle = 0.0
    last_sent = {c.id: 0 for c in controllers}
    try:
        while True:
            now = time.monotonic()
            if args.duration_s > 0 and now - start >= args.duration_s:
                break
            if now >= next_send:
                t = now - start
                # Swing +-0.2 rad at 1 Hz, or a serve: raise to 80 deg, hold, lower.
                target = 0.2 * math.sin(2 * math.pi * t)
                if args.serve_every > 0:
                    phase = t % args.serve_every
                    raised = math.radians(80)
                    if phase < 0.3:
                        target = raised * phase / 0.3
                    elif phase < 0.8:
                        target = raised
                    elif phase < 1.1:
                        target = raised * (1.1 - phase) / 0.3
                rate_z = (target - angle) / period
                angle = target
                for c in controllers:
                    c.send(pi, angle, rate_z)
                next_send += period
                if next_send < now - 0.1:
                    next_send = now  # Do not burst after a stall.
            timeout = max(0.0, min(next_send, next_print) - time.monotonic())
            ready, _, _ = select.select([c.sock for c in controllers], [], [], timeout)
            for c in controllers:
                if c.sock in ready:
                    c.receive()
                c.expire(time.monotonic())
            now = time.monotonic()
            if not args.quiet and now >= next_print:
                next_print += 1.0
                for c in controllers:
                    rate = c.stats["sent"] - last_sent[c.id]
                    last_sent[c.id] = c.stats["sent"]
                    print(f"[{now - start:5.1f} s] c{c.id} {rate} Hz sent {c.stats['sent']} "
                          f"matched {c.stats['matched']} timeouts {c.stats['timeouts']} "
                          f"late {c.stats['late']} | {rtt_text(c.window_rtts)} | "
                          f"cues hit {c.stats['cue_HIT']} miss {c.stats['cue_MISS']}", flush=True)
                    c.window_rtts = []
    except KeyboardInterrupt:
        pass

    # Let in-flight replies arrive, then retire what is still open.
    drain_end = time.monotonic() + 0.1
    while time.monotonic() < drain_end:
        ready, _, _ = select.select([c.sock for c in controllers], [], [], 0.01)
        for c in controllers:
            if c.sock in ready:
                c.receive()
            c.expire(time.monotonic())
    elapsed = time.monotonic() - start
    for c in controllers:
        s = c.stats
        loss = 100.0 * s["timeouts"] / s["sent"] if s["sent"] else 0.0
        print(f"fake_controller: final c{c.id} sent {s['sent']} ({s['sent'] / elapsed:.1f}/s) "
              f"duplicates_sent {s['duplicates_sent']} "
              f"matched {s['matched']} timeouts {s['timeouts']} ({loss:.2f}%) late {s['late']} "
              f"duplicate {s['duplicate']} unknown {s['unknown']} invalid {s['invalid']} "
              f"wrong_session {s['wrong_session']} not_canonical {s['not_canonical']} | "
              f"{rtt_text(c.rtts)} | outcomes {dict(c.outcomes)} | cues hit {s['cue_HIT']} "
              f"miss {s['cue_MISS']} dup_suppressed {s['duplicate_cue_suppressed']} "
              f"late_suppressed {s['late_cue_suppressed']}", flush=True)
    if args.journal:
        with open(args.journal, "w", encoding="utf-8") as f:
            f.write("controller_id,request_seq,send_s,reply_s,rtt_ms,outcome,cue,cue_id,eligible\n")
            for c in controllers:
                for cid, seq, t0, tr, outcome, cue, cue_id, eligible in c.journal:
                    rtt = f"{(tr - t0) * 1e3:.3f}" if tr is not None else ""
                    reply = f"{tr:.6f}" if tr is not None else ""
                    f.write(f"{cid},{seq},{t0:.6f},{reply},{rtt},{outcome},{cue},{cue_id},"
                            f"{eligible}\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
