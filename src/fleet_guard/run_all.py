"""Single-command launcher running MuJoCo (main thread) + gRPC + FastAPI REST/SSE."""

from __future__ import annotations

import os
import signal
import threading
import time

import uvicorn
from dotenv import load_dotenv

from fleet_guard.gateway.grpc_server import MainThreadDispatcher, create_grpc_server
from fleet_guard.gateway.rest_api import create_app
from fleet_guard.sim_warehouse.simulator import WarehouseSimulator


def main() -> None:
    load_dotenv()
    grpc_host = os.getenv("GRPC_HOST", "127.0.0.1")
    grpc_port = int(os.getenv("GRPC_PORT", "50051"))
    api_host = os.getenv("API_HOST", "127.0.0.1")
    api_port = int(os.getenv("API_PORT", "8000"))

    dispatcher = MainThreadDispatcher()
    sim = WarehouseSimulator(enable_renderer=True)
    sim.refresh_all_cameras()

    grpc_server, bound_port = create_grpc_server(
        sim=sim,
        host=grpc_host,
        port=grpc_port,
        dispatcher=dispatcher,
        live_step_sleep_sec=0.004,
    )
    app = create_app(grpc_target=f"127.0.0.1:{bound_port}")

    config = uvicorn.Config(app, host=api_host, port=api_port, log_level="info")
    api_server = uvicorn.Server(config)
    api_thread = threading.Thread(target=api_server.run, daemon=True)
    api_thread.start()

    stop_event = threading.Event()

    def _handle_sig(_signum: int, _frame: object) -> None:
        stop_event.set()
        api_server.should_exit = True

    signal.signal(signal.SIGINT, _handle_sig)
    signal.signal(signal.SIGTERM, _handle_sig)

    print(
        f"[ros2-vlm-fleet-guard] gRPC on {grpc_host}:{bound_port} | "
        f"REST/SSE on http://{api_host}:{api_port}"
    )
    last_render = time.time()
    try:
        while not stop_event.is_set():
            dispatcher.pump_once(timeout=0.03)
            now = time.time()
            if now - last_render >= 0.25:
                sim.refresh_all_cameras()
                last_render = now
    finally:
        grpc_server.stop(grace=1.0)
        sim.close()


if __name__ == "__main__":
    main()
