#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Fake camera tracking: motion.v03 skeleton_frame + frame_status to the Pi.

Sends one SkeletonFrame (one person, COCO shoulders and wrists, normalized
image coordinates of a 640x480 image) and one FrameStatus per frame to Pi UDP
41020. The camera faces the player, so the player's right shoulder appears on
the image left. The right wrist moves on a circle in front of the body.

Usage: python tools/fake_camera.py [--pi-host 127.0.0.1] [--pi-port 41020]
           [--rate 30] [--person 1] [--duration-s S]
"""

import argparse
import math
import signal
import socket
import sys
import time

import motion_proto

LEFT_SHOULDER, RIGHT_SHOULDER, LEFT_WRIST, RIGHT_WRIST = 5, 6, 9, 10


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--pi-host", default="127.0.0.1")
    parser.add_argument("--pi-port", type=int, default=41020)
    parser.add_argument("--rate", type=float, default=30.0, help="frames/s (30..60)")
    parser.add_argument("--person", type=int, default=1)
    parser.add_argument("--duration-s", type=float, default=0.0)
    args = parser.parse_args()

    pb, _ = motion_proto.load()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    pi = (args.pi_host, args.pi_port)
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt))
    print(f"fake_camera: person {args.person} at {args.rate:g} Hz -> {pi[0]}:{pi[1]}", flush=True)

    start = time.monotonic()
    frame_id = 0
    seq = 0
    try:
        while args.duration_s <= 0 or time.monotonic() - start < args.duration_s:
            t = time.monotonic() - start
            frame_id += 1
            capture_us = int(time.monotonic() * 1e6)
            joints = {
                LEFT_SHOULDER: (0.58, 0.40),
                RIGHT_SHOULDER: (0.42, 0.40),
                # 0.16 image widths = one shoulder width; circle radius 0.1.
                RIGHT_WRIST: (0.35 + 0.1 * math.cos(2 * math.pi * 0.5 * t),
                              0.45 + 0.1 * math.sin(2 * math.pi * 0.5 * t)),
                LEFT_WRIST: (0.62, 0.62),
            }
            seq += 1
            env = pb.Envelope(major=0, minor=3, sender_id=20, message_seq=seq,
                              sent_time_us=capture_us, clock_id=3)
            sk = env.skeleton_frame
            sk.frame_id = frame_id
            sk.person_id = args.person
            sk.capture.value_us = capture_us
            sk.capture.clock_id = 3
            sk.capture.kind = pb.PRESENTATION
            sk.capture.timing_valid = True
            sk.image_width = 640
            sk.image_height = 480
            sk.calibration_id = 1
            sk.state = pb.TRACKED
            for index, (x, y) in sorted(joints.items()):
                j = sk.joints.add()
                j.coco_joint_index = index
                j.x_normalized = x
                j.y_normalized = y
                j.score = 0.9
                j.state = pb.TRACKED
            sock.sendto(env.SerializeToString(), pi)
            seq += 1
            status = pb.Envelope(major=0, minor=3, sender_id=20, message_seq=seq,
                                 sent_time_us=capture_us, clock_id=3)
            status.frame_status.frame_id = frame_id
            status.frame_status.person_ids.append(args.person)
            status.frame_status.camera_ready = True
            sock.sendto(status.SerializeToString(), pi)
            time.sleep(max(0.0, start + frame_id / args.rate - time.monotonic()))
    except KeyboardInterrupt:
        pass
    print(f"fake_camera: final frames {frame_id}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
