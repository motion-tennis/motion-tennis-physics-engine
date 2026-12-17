# SPDX-License-Identifier: MIT
"""Loads motion_v03_pb2 / motion_v04_pb2 for the dashboard.

Order: pre-generated modules in ./generated (so the Pi only needs the
`protobuf` runtime), else generate from ../../proto at start with grpc_tools
or a system protoc (same approach as tools/motion_proto.py).

Pre-generate (on a machine with grpcio-tools, protoc version <= the target's
protobuf runtime):  python tools/pi_dashboard/proto_loader.py
"""

import importlib
import pathlib
import subprocess
import sys
import tempfile

HERE = pathlib.Path(__file__).resolve().parent
PROTO_DIR = HERE.parent.parent / "proto"
GEN_DIR = HERE / "generated"
FILES = ("motion_v03.proto", "motion_v04.proto")


def _protoc(out_dir):
    args = [f"-I{PROTO_DIR}", f"--python_out={out_dir}"] + [str(PROTO_DIR / f) for f in FILES]
    try:
        from grpc_tools import protoc
        if protoc.main(["protoc"] + args) != 0:
            raise RuntimeError("protoc (grpc_tools) failed")
    except ImportError:
        subprocess.run(["protoc"] + args, check=True)


def load():
    """Returns (v03, v04) generated modules."""
    if (GEN_DIR / "motion_v03_pb2.py").exists() and (GEN_DIR / "motion_v04_pb2.py").exists():
        sys.path.insert(0, str(GEN_DIR))
    else:
        out_dir = pathlib.Path(tempfile.mkdtemp(prefix="motion_pb2_"))
        _protoc(out_dir)
        sys.path.insert(0, str(out_dir))
    return importlib.import_module("motion_v03_pb2"), importlib.import_module("motion_v04_pb2")


if __name__ == "__main__":
    GEN_DIR.mkdir(exist_ok=True)
    _protoc(GEN_DIR)
    print(f"generated Python Protobuf code in {GEN_DIR}")
