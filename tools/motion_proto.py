# SPDX-License-Identifier: MIT
"""Generates motion_v03_pb2 / motion_v04_pb2 from ../proto at runtime and imports them.

Same approach as the controller's tools/udp_receiver.py: grpc_tools ships its own
protoc, so no system protoc is needed (it is used as a fallback).
"""

import importlib
import pathlib
import subprocess
import sys
import tempfile

PROTO_DIR = pathlib.Path(__file__).resolve().parent.parent / "proto"


def load():
    """Returns (v03, v04) generated modules."""
    out_dir = pathlib.Path(tempfile.mkdtemp(prefix="motion_pb2_"))
    files = [str(PROTO_DIR / "motion_v03.proto"), str(PROTO_DIR / "motion_v04.proto")]
    args = [f"-I{PROTO_DIR}", f"--python_out={out_dir}"] + files
    try:
        from grpc_tools import protoc
        if protoc.main(["protoc"] + args) != 0:
            sys.exit("protoc (grpc_tools) failed")
    except ImportError:
        subprocess.run(["protoc"] + args, check=True)
    sys.path.insert(0, str(out_dir))
    return importlib.import_module("motion_v03_pb2"), importlib.import_module("motion_v04_pb2")


class Keyboard:
    """Non-blocking single-key input on Windows and Linux/macOS terminals."""

    def __init__(self):
        import os
        self.restore = None
        self.windows = os.name == "nt"
        if not self.windows and sys.stdin.isatty():
            import termios
            import tty
            fd = sys.stdin.fileno()
            old = termios.tcgetattr(fd)
            tty.setcbreak(fd)
            self.restore = lambda: termios.tcsetattr(fd, termios.TCSADRAIN, old)

    def keys(self):
        result = []
        if self.windows:
            import msvcrt
            while msvcrt.kbhit():
                result.append(msvcrt.getwch().lower())
        elif self.restore is not None:
            import select
            while select.select([sys.stdin], [], [], 0)[0]:
                char = sys.stdin.read(1)
                if not char:
                    break
                result.append(char.lower())
        return result

    def close(self):
        if self.restore:
            self.restore()


def percentile(sorted_values, p):
    """Nearest-rank percentile of an already sorted list (None if empty)."""
    if not sorted_values:
        return None
    import math
    rank = max(1, math.ceil(p / 100.0 * len(sorted_values)))
    return sorted_values[rank - 1]
