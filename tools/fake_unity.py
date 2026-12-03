#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Fake Unity for the proposed motion.v04 Pi <-> Unity contract.

Reference for the game team: receives every RacketInput on UDP 41050 and
answers each one with exactly one InputResult to the Pi (UDP 41051, Pi address
taken from the datagram source). It also prints the Pi's PiStatus.

Rules it follows (see proto/motion_v04.proto):
- one InputResult per RacketInput, identity copied unchanged;
- unity_session_id random and nonzero per start, also in Envelope.sender_session_id;
- contact_id only for HIT, strictly increasing within the session.

Keys: h = next input is a HIT, m = next input is a COMPLETED_MISS, q = quit.
Requirements: pip install -r tools/requirements.txt
Usage: python tools/fake_unity.py [--port 41050] [--pi-port 41051]
                                  [--hit-every S] [--miss-every S] [--drop-rate P]
                                  [--duration-s S] [--quiet]
"""

import argparse
import collections
import random
import signal
import socket
import sys
import time

import motion_proto

WIRE_MAX = (1 << 56) - 1


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--port", type=int, default=41050, help="RacketInput port (default 41050)")
    parser.add_argument("--pi-port", type=int, default=41051, help="Pi result port (default 41051)")
    parser.add_argument("--hit-every", type=float, default=0.0, metavar="S",
                        help="report a HIT every S seconds (0 = only on key h)")
    parser.add_argument("--miss-every", type=float, default=0.0, metavar="S",
                        help="report a COMPLETED_MISS every S seconds")
    parser.add_argument("--drop-rate", type=float, default=0.0, metavar="P",
                        help="do not answer this fraction of inputs (tests Pi timeouts)")
    parser.add_argument("--duration-s", type=float, default=0.0)
    parser.add_argument("--quiet", action="store_true", help="only the final summary")
    args = parser.parse_args()

    v3, v4 = motion_proto.load()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", args.port))
    sock.settimeout(0.05)
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt))

    session = random.randint(1, WIRE_MAX)
    message_seq = 0
    tick = 0
    contact_id = 0
    pending = None  # "hit" or "miss" for the next input
    start = time.monotonic()
    next_hit = start + args.hit_every if args.hit_every > 0 else None
    next_miss = start + args.miss_every if args.miss_every > 0 else None
    stats = collections.Counter()
    seen = set()  # (pi_session, controller, boot, request) to detect Pi resends
    last_status = None
    next_print = start + 1.0
    keyboard = motion_proto.Keyboard()
    print(f"fake_unity: session {session:014x}, listening on UDP {args.port}, "
          f"results to <source>:{args.pi_port}. Keys: h=hit m=miss q=quit", flush=True)

    try:
        while True:
            now = time.monotonic()
            if args.duration_s > 0 and now - start >= args.duration_s:
                break
            for key in keyboard.keys():
                if key == "q":
                    raise KeyboardInterrupt
                if key in ("h", "m"):
                    pending = "hit" if key == "h" else "miss"
            if next_hit and now >= next_hit:
                pending, next_hit = "hit", next_hit + args.hit_every
            if next_miss and now >= next_miss:
                pending, next_miss = "miss", next_miss + args.miss_every

            try:
                data, address = sock.recvfrom(2048)
            except socket.timeout:
                data = None
            if data is not None:
                env = v4.Envelope()
                try:
                    env.ParseFromString(data)
                except Exception:  # noqa: BLE001 - count any decode error
                    stats["decode_errors"] += 1
                    data = None
            if data is not None and (env.major, env.minor) != (0, 4):
                stats["wrong_version"] += 1
                data = None

            if data is not None and env.WhichOneof("body") == "pi_status":
                stats["status"] += 1
                last_status = env.pi_status
            elif data is not None and env.WhichOneof("body") == "racket_input":
                stats["inputs"] += 1
                ri = env.racket_input
                key = (ri.identity.pi_session_id, ri.identity.controller_id,
                       ri.identity.controller_boot_session, ri.identity.request_sequence)
                stats["duplicate_inputs"] += key in seen
                seen.add(key)
                if len(seen) > 100000:
                    seen.clear()
                stats["with_position"] += ri.position_valid
                stats["serve_candidates"] += ri.serve_candidate
                if args.drop_rate > 0 and random.random() < args.drop_rate:
                    stats["dropped"] += 1
                    continue

                tick += 1
                out = v4.Envelope(major=0, minor=4, sender_session_id=session)
                message_seq += 1
                out.message_seq = message_seq
                res = out.input_result
                res.identity.CopyFrom(ri.identity)
                res.gesture_id = ri.gesture_id
                res.unity_session_id = session
                res.unity_tick = tick
                res.serve = v4.SERVE_USED if ri.serve_candidate else v4.SERVE_NOT_SUPPLIED
                if pending == "hit":
                    contact_id += 1
                    res.disposition = v4.HIT
                    res.contact_id = contact_id
                    res.contact_tick = tick
                    res.feedback_eligible = True
                    stats["hits"] += 1
                    print(f">> HIT contact {contact_id} -> controller {ri.identity.controller_id} "
                          f"request {ri.identity.request_sequence}", flush=True)
                elif pending == "miss":
                    res.disposition = v4.COMPLETED_MISS
                    res.feedback_eligible = True
                    stats["misses"] += 1
                    print(f">> COMPLETED_MISS -> controller {ri.identity.controller_id} "
                          f"request {ri.identity.request_sequence}", flush=True)
                else:
                    res.disposition = v4.APPLIED_NO_CONTACT
                pending = None
                sock.sendto(out.SerializeToString(), (address[0], args.pi_port))
                stats["results"] += 1
            elif data is not None:
                stats["unexpected_body"] += 1

            if not args.quiet and now >= next_print:
                next_print += 1.0
                line = (f"[{now - start:5.1f} s] inputs {stats['inputs']} results {stats['results']}"
                        f" hits {stats['hits']} misses {stats['misses']} pos {stats['with_position']}"
                        f" serve {stats['serve_candidates']} dropped {stats['dropped']}")
                if last_status is not None:
                    s = last_status
                    ctrls = " ".join(f"c{c.controller_id}/s{c.player_slot}:"
                                     f"{'up' if c.connected else 'DOWN'}:{c.samples_per_s:.0f}Hz"
                                     for c in s.controllers)
                    line += (f" | pi {s.pi_session_id:014x} cam {'up' if s.camera_connected else 'down'}"
                             f" {ctrls} sent {s.inputs_sent} ok {s.results_accepted}"
                             f" timeouts {s.timeouts} cues {s.feedback_routed}"
                             f" rejected {s.inputs_rejected} replies {s.replies_sent}")
                print(line, flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        keyboard.close()
    print("fake_unity: final " + " ".join(f"{k}={v}" for k, v in sorted(stats.items())), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
