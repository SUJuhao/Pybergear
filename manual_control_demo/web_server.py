from __future__ import annotations

import argparse
import asyncio
from contextlib import asynccontextmanager
from pathlib import Path

import uvicorn
from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel

from config_loader import load_config
from manual_control_demo.hardware import ManualHardwareBridge
from manual_control_demo.web_runtime import ManualWebRuntime


STATIC_ROOT = Path(__file__).resolve().parent / "web_static"


class GearRequest(BaseModel):
    axis: str
    gear: int


class SpeedSettingsRequest(BaseModel):
    speeds: dict[str, float]


def create_app(runtime: ManualWebRuntime) -> FastAPI:
    @asynccontextmanager
    async def lifespan(_: FastAPI):
        runtime.start()
        yield
        runtime.close()

    app = FastAPI(
        title="Pybergear Manual Control API",
        version="1.0.0",
        lifespan=lifespan,
    )
    app.add_middleware(
        CORSMiddleware,
        allow_origins=["*"],
        allow_methods=["GET", "POST", "OPTIONS"],
        allow_headers=["*"],
    )
    app.mount("/static", StaticFiles(directory=STATIC_ROOT), name="static")

    @app.get("/", include_in_schema=False)
    def index():
        return FileResponse(STATIC_ROOT / "index.html")

    @app.get("/api/health")
    def health():
        return {"status": "ok", "hardware_state": runtime.hardware.state.value}

    @app.get("/api/state")
    def state():
        return runtime.snapshot()

    @app.post("/api/connect")
    def connect():
        return _run_action(runtime, runtime.connect)

    @app.post("/api/arm")
    def arm():
        return _run_action(runtime, runtime.arm)

    @app.post("/api/gear")
    def gear(request: GearRequest):
        if request.gear not in {-2, -1, 0, 1, 2}:
            raise HTTPException(status_code=422, detail="Gear must be -2 through 2")
        return _run_action(
            runtime,
            lambda: runtime.set_gear(request.axis, request.gear),
        )

    @app.post("/api/speeds")
    def speeds(request: SpeedSettingsRequest):
        return _run_action(
            runtime,
            lambda: runtime.apply_speed_settings(request.speeds),
        )

    @app.post("/api/soft-stop")
    def soft_stop():
        return _run_action(runtime, runtime.soft_stop)

    @app.post("/api/emergency-stop")
    def emergency_stop():
        return _run_action(runtime, runtime.emergency_stop)

    @app.post("/api/disconnect")
    def disconnect():
        return _run_action(runtime, runtime.disconnect)

    @app.websocket("/ws")
    async def websocket_state(websocket: WebSocket):
        await websocket.accept()
        try:
            while True:
                await websocket.send_json(
                    {"type": "state", "data": runtime.snapshot()}
                )
                await asyncio.sleep(0.05)
        except (WebSocketDisconnect, RuntimeError):
            return

    return app


def _run_action(runtime: ManualWebRuntime, action):
    try:
        result = action()
    except KeyError as exc:
        raise HTTPException(status_code=404, detail=f"Unknown axis: {exc.args[0]}") from None
    except (RuntimeError, ValueError) as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from None
    return {"ok": True, "result": result, "state": runtime.snapshot()}


def build_runtime(args: argparse.Namespace) -> ManualWebRuntime:
    config = load_config(args.config)
    ratios = config["joint_euclidean"]["gear_ratio"]
    hardware = ManualHardwareBridge(
        port=args.can_port or str(config["serial"]["port"]),
        baud_rate=int(config["serial"]["baud_rate"]),
        axis_motor_ids={
            "slewing": int(config["motors"]["rotation"]["can_id"]),
            "trolleying": int(config["motors"]["trolley"]["can_id"]),
            "hoisting": int(config["motors"]["lifting"]["can_id"]),
        },
        gear_ratios={
            "slewing": float(ratios[0]),
            "trolleying": float(ratios[1]),
            "hoisting": float(ratios[2]),
        },
        current_limit_a=args.current_limit_a,
        axis_current_limits_a={"hoisting": args.hoist_current_limit_a},
    )
    return ManualWebRuntime(hardware, update_hz=args.update_hz)


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Serve browser manual control")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8125)
    parser.add_argument("--config", default="config.json")
    parser.add_argument("--can-port", default="COM5")
    parser.add_argument("--current-limit-a", type=float, default=3.0)
    parser.add_argument("--hoist-current-limit-a", type=float, default=9.0)
    parser.add_argument("--update-hz", type=float, default=100.0)
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> None:
    args = parse_args(argv)
    runtime = build_runtime(args)
    uvicorn.run(
        create_app(runtime),
        host=args.host,
        port=args.port,
        log_level="info",
    )


if __name__ == "__main__":
    main()
