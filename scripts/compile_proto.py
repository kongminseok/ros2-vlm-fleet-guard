"""Compile proto/fleet_control.proto into src/fleet_guard/gateway/generated/."""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PROTO_DIR = ROOT / "proto"
OUT_DIR = ROOT / "src" / "fleet_guard" / "gateway" / "generated"


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    (OUT_DIR / "__init__.py").write_text(
        '"""Generated protobuf & gRPC stubs for fleet_control.proto."""\n',
        encoding="utf-8",
    )
    cmd = [
        sys.executable,
        "-m",
        "grpc_tools.protoc",
        f"-I{PROTO_DIR}",
        f"--python_out={OUT_DIR}",
        f"--grpc_python_out={OUT_DIR}",
        str(PROTO_DIR / "fleet_control.proto"),
    ]
    subprocess.run(cmd, check=True)

    # Fix relative import inside generated grpc stub for clean package imports
    grpc_file = OUT_DIR / "fleet_control_pb2_grpc.py"
    text = grpc_file.read_text(encoding="utf-8")
    fixed = text.replace(
        "import fleet_control_pb2 as fleet__control__pb2",
        "from . import fleet_control_pb2 as fleet__control__pb2",
    )
    grpc_file.write_text(fixed, encoding="utf-8")
    print(f"Compiled proto stubs into {OUT_DIR}")


if __name__ == "__main__":
    main()
