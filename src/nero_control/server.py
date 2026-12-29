"""FastAPI REST + WebSocket server, go2rtc camera proxy, and dashboard host."""

from __future__ import annotations

import argparse
import asyncio
import logging
import os
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Any, Dict, Optional

import httpx
import uvicorn
import websockets
import yaml
from fastapi import FastAPI, HTTPException, Query, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, Response, StreamingResponse

from .backend_base import NeroBackend
from .backend_hardware import HardwareNeroBackend
from .backend_sim import SimNeroBackend
from .controller import ControllerStateError, LeaseError, NeroController
from .models import (
    EnableReq,
    FloorModeReq,
    GripperReq,
    LeaseAcquireReq,
    LeaseTokenReq,
    MoveCReq,
    MoveJReq,
    MovePoseReq,
    ParkReq,
    ReadyReq,
    SafetyConfig,
    StreamTargetMsg,
)
from .safety import SafetyViolation

log = logging.getLogger("nero_control.server")
STATIC_DIR = Path(__file__).parent / "static"


def load_config(path: Optional[str]) -> Dict[str, Any]:
    if not path:
        return {}
    p = Path(path)
    if not p.exists():
        log.warning("Config path %s not found; using defaults", p)
        return {}
    with p.open("r", encoding="utf-8") as f:
        return yaml.safe_load(f) or {}


def _map_error(exc: Exception) -> HTTPException:
    if isinstance(exc, LeaseError):
        return HTTPException(status_code=403, detail=str(exc))
    if isinstance(exc, SafetyViolation):
        return HTTPException(status_code=422, detail=str(exc))
    if isinstance(exc, ControllerStateError):
        return HTTPException(status_code=409, detail=str(exc))
    return HTTPException(status_code=500, detail=str(exc))


def create_app(
    *,
    backend: Optional[NeroBackend] = None,
    safety_cfg: Optional[SafetyConfig] = None,
    go2rtc_url: str = "http://127.0.0.1:1984",
    camera_stream: str = "bench1_cam",
) -> FastAPI:
    cfg = safety_cfg or SafetyConfig()
    if backend is None:
        backend = SimNeroBackend(cfg)
    controller = NeroController(backend, cfg)
    go2rtc_base = go2rtc_url.rstrip("/")

    @asynccontextmanager
    async def lifespan(app: FastAPI):
        await asyncio.to_thread(controller.start)
        app.state.http = httpx.AsyncClient(timeout=httpx.Timeout(10.0, read=None))
        try:
            yield
        finally:
            await app.state.http.aclose()
            await asyncio.to_thread(controller.stop)

    app = FastAPI(title="NERO L1+L2 Control Daemon", version="0.1.0", lifespan=lifespan)
    app.state.controller = controller
    app.state.go2rtc_base = go2rtc_base
    app.state.camera_stream = camera_stream

    # ------------------------------------------------------------------
    # Dashboard UI
    # ------------------------------------------------------------------
    @app.get("/")
    async def dashboard_index():
        return FileResponse(STATIC_DIR / "index.html")

    # ------------------------------------------------------------------
    # Read-Only Telemetry & Health (No Lease Required)
    # ------------------------------------------------------------------
    @app.get("/api/health")
    async def health():
        st = controller.get_state()
        return {
            "ok": st.connected and st.ready,
            "backend": st.backend,
            "mode": st.mode,
            "armed": st.armed,
            "can_hz": st.can_hz,
        }

    @app.get("/api/state")
    async def get_state():
        return controller.get_state()

    @app.get("/api/events")
    async def get_events(limit: int = Query(default=50, ge=1, le=100)):
        return {"events": controller.get_events(limit=limit)}

    @app.get("/api/config")
    async def get_config():
        is_mujoco = hasattr(backend, "render_jpeg")
        renderer_enabled = bool(getattr(backend, "_enable_renderer", True)) if is_mujoco else True
        return {
            "backend": backend.name,
            "safety": controller.cfg.model_dump(),
            "camera_backend": "mujoco" if is_mujoco else "go2rtc",
            "renderer_enabled": renderer_enabled,
            "camera_stream": camera_stream,
            "camera_streams": (
                [
                    {"id": "bench1_cam", "label": "Bench 1 Side (Sim)"},
                    {"id": "overhead_cam", "label": "Overhead Workbench (Sim)"},
                    {"id": "iso_cam", "label": "3/4 Isometric (Sim)"},
                ]
                if is_mujoco
                else [
                    {"id": "bench1_cam", "label": "1080p Main"},
                    {"id": "bench1_cam_sub", "label": "720p Sub"},
                ]
            ),
        }

    # ------------------------------------------------------------------
    # Lease Management
    # ------------------------------------------------------------------
    @app.post("/api/lease/acquire")
    async def lease_acquire(req: LeaseAcquireReq):
        try:
            return controller.acquire_lease(req.owner, ttl_s=req.ttl_s, force=req.force)
        except Exception as exc:
            raise _map_error(exc)

    @app.post("/api/lease/heartbeat")
    async def lease_heartbeat(req: LeaseTokenReq):
        try:
            return controller.heartbeat_lease(req.token)
        except Exception as exc:
            raise _map_error(exc)

    @app.post("/api/lease/release")
    async def lease_release(req: LeaseTokenReq):
        try:
            controller.release_lease(req.token)
            return {"ok": True}
        except Exception as exc:
            raise _map_error(exc)

    # ------------------------------------------------------------------
    # Mode A: Lifecycle, Hold, E-Stop, Ready, Park
    # ------------------------------------------------------------------
    @app.post("/api/enable")
    async def enable(req: EnableReq):
        try:
            return await asyncio.to_thread(controller.enable, req.token)
        except Exception as exc:
            raise _map_error(exc)

    @app.post("/api/disable")
    async def disable(req: EnableReq):
        try:
            return await asyncio.to_thread(controller.disable, req.token)
        except Exception as exc:
            raise _map_error(exc)

    @app.post("/api/floor_mode")
    async def floor_mode(req: FloorModeReq):
        try:
            return controller.set_floor_mode(req.token, req.floor_mode)
        except Exception as exc:
            raise _map_error(exc)

    @app.post("/api/hold")
    async def hold():
        return await asyncio.to_thread(controller.hold, "REST /api/hold")

    @app.post("/api/estop")
    async def estop():
        return await asyncio.to_thread(controller.estop, "REST /api/estop")

    @app.post("/api/clear_estop")
    async def clear_estop(req: LeaseTokenReq):
        try:
            return controller.clear_estop(req.token)
        except Exception as exc:
            raise _map_error(exc)

    @app.post("/api/ready")
    async def go_ready(req: ReadyReq):
        try:
            return await asyncio.to_thread(
                controller.go_ready, req.token, req.speed_pct, req.wait
            )
        except Exception as exc:
            raise _map_error(exc)

    @app.post("/api/park")
    async def park(req: ParkReq):
        try:
            return await asyncio.to_thread(controller.park, req.token, req.disarm)
        except Exception as exc:
            raise _map_error(exc)

    # ------------------------------------------------------------------
    # Mode B: Guarded Firmware PTP / Cartesian / Gripper Moves
    # ------------------------------------------------------------------
    @app.post("/api/move_j")
    async def move_j(req: MoveJReq):
        try:
            return await asyncio.to_thread(
                controller.move_j,
                req.token,
                joints_rad=req.joints_rad,
                joints_deg=req.joints_deg,
                speed_pct=req.speed_pct,
                floor_mode=req.floor_mode,
                wait=req.wait,
                timeout_s=req.timeout_s,
            )
        except Exception as exc:
            raise _map_error(exc)

    @app.post("/api/move_p")
    async def move_p(req: MovePoseReq):
        try:
            return await asyncio.to_thread(
                controller.move_p,
                req.token,
                req.pose,
                speed_pct=req.speed_pct,
                floor_mode=req.floor_mode,
                wait=req.wait,
                timeout_s=req.timeout_s,
            )
        except Exception as exc:
            raise _map_error(exc)

    @app.post("/api/move_l")
    async def move_l(req: MovePoseReq):
        try:
            return await asyncio.to_thread(
                controller.move_l,
                req.token,
                req.pose,
                speed_pct=req.speed_pct,
                floor_mode=req.floor_mode,
                wait=req.wait,
                timeout_s=req.timeout_s,
            )
        except Exception as exc:
            raise _map_error(exc)

    @app.post("/api/move_c")
    async def move_c(req: MoveCReq):
        try:
            return await asyncio.to_thread(
                controller.move_c,
                req.token,
                req.mid_pose,
                req.end_pose,
                speed_pct=req.speed_pct,
                floor_mode=req.floor_mode,
                wait=req.wait,
                timeout_s=req.timeout_s,
            )
        except Exception as exc:
            raise _map_error(exc)

    @app.post("/api/gripper")
    async def gripper(req: GripperReq):
        try:
            return await asyncio.to_thread(
                controller.move_gripper, req.token, req.width_m, req.force_n, req.wait_s
            )
        except Exception as exc:
            raise _map_error(exc)

    @app.post("/api/stream/stop")
    async def stream_stop(req: LeaseTokenReq):
        try:
            return await asyncio.to_thread(controller.stop_stream, req.token)
        except Exception as exc:
            raise _map_error(exc)

    # ------------------------------------------------------------------
    # WebSockets: Read-only Telemetry Fan-out & 50 Hz STREAM_JS
    # ------------------------------------------------------------------
    @app.websocket("/ws/state")
    async def ws_state(ws: WebSocket, hz: float = 15.0):
        await ws.accept()
        interval = 1.0 / max(1.0, min(hz, 50.0))
        try:
            while True:
                payload = {
                    "state": controller.get_state().model_dump(),
                    "events": controller.get_events(limit=25),
                }
                await ws.send_json(payload)
                await asyncio.sleep(interval)
        except WebSocketDisconnect:
            return

    @app.websocket("/ws/stream")
    async def ws_stream(ws: WebSocket):
        await ws.accept()
        try:
            while True:
                raw = await ws.receive_json()
                try:
                    msg = StreamTargetMsg.model_validate(raw)
                    controller.push_stream_target(
                        msg.token,
                        joints_rad=msg.joints_rad,
                        joints_deg=msg.joints_deg,
                        dq_deg_s=msg.dq_deg_s,
                        gripper_width_m=msg.gripper_width_m,
                        gripper_force_n=msg.gripper_force_n,
                        floor_mode=msg.floor_mode,
                    )
                    await ws.send_json(
                        {"ok": True, "state": controller.get_state().model_dump()}
                    )
                except Exception as exc:
                    await ws.send_json({"ok": False, "error": str(exc)})
        except WebSocketDisconnect:
            return

    # ------------------------------------------------------------------
    # Camera Endpoints: Native MuJoCo Renderer OR go2rtc Reverse Proxy
    # ------------------------------------------------------------------
    @app.get("/cam/frame.jpeg")
    async def cam_frame(src: Optional[str] = None):
        stream = src or camera_stream
        if hasattr(backend, "render_jpeg"):
            try:
                jpg = await asyncio.to_thread(backend.render_jpeg, stream)
                return Response(
                    content=jpg,
                    media_type="image/jpeg",
                    headers={"Cache-Control": "no-store"},
                )
            except Exception as exc:
                raise HTTPException(status_code=503, detail=f"MuJoCo render error: {exc}")
        try:
            r = await app.state.http.get(
                f"{go2rtc_base}/api/frame.jpeg", params={"src": stream}, timeout=5.0
            )
            if r.status_code != 200:
                raise HTTPException(status_code=502, detail=f"go2rtc status {r.status_code}")
            return Response(
                content=r.content,
                media_type="image/jpeg",
                headers={"Cache-Control": "no-store"},
            )
        except HTTPException:
            raise
        except Exception as exc:
            raise HTTPException(status_code=503, detail=f"Camera unavailable: {exc}")

    @app.get("/cam/mjpeg")
    async def cam_mjpeg(src: Optional[str] = None, fps: float = Query(default=15.0, ge=1.0, le=30.0)):
        """Live MJPEG stream from MuJoCo offscreen renderer (or go2rtc snapshots)."""
        stream = src or camera_stream
        interval = 1.0 / fps

        async def mjpeg_iter():
            while True:
                t0 = asyncio.get_running_loop().time()
                try:
                    if hasattr(backend, "render_jpeg"):
                        jpg = await asyncio.to_thread(backend.render_jpeg, stream)
                    else:
                        r = await app.state.http.get(
                            f"{go2rtc_base}/api/frame.jpeg", params={"src": stream}, timeout=5.0
                        )
                        jpg = r.content if r.status_code == 200 else None
                    if jpg:
                        yield (
                            b"--frame\r\nContent-Type: image/jpeg\r\n"
                            + f"Content-Length: {len(jpg)}\r\n\r\n".encode()
                            + jpg
                            + b"\r\n"
                        )
                except Exception:
                    await asyncio.sleep(0.5)
                    continue
                rem = interval - (asyncio.get_running_loop().time() - t0)
                if rem > 0:
                    await asyncio.sleep(rem)

        return StreamingResponse(
            mjpeg_iter(),
            media_type="multipart/x-mixed-replace; boundary=frame",
            headers={"Cache-Control": "no-store"},
        )

    @app.get("/cam/stream.mp4")
    async def cam_stream_mp4(src: Optional[str] = None):
        stream = src or camera_stream
        url = f"{go2rtc_base}/api/stream.mp4?src={stream}"

        async def body_iter():
            async with app.state.http.stream("GET", url) as resp:
                async for chunk in resp.aiter_bytes(chunk_size=16384):
                    yield chunk

        return StreamingResponse(
            body_iter(),
            media_type="video/mp4",
            headers={"Cache-Control": "no-store"},
        )

    @app.websocket("/cam/ws")
    async def cam_ws_proxy(ws: WebSocket, src: Optional[str] = None):
        """Transparent WebSocket proxy to go2rtc MSE/WebRTC signaling."""
        await ws.accept()
        stream = src or camera_stream
        ws_base = go2rtc_base.replace("http://", "ws://").replace("https://", "wss://")
        upstream_url = f"{ws_base}/api/ws?src={stream}"
        try:
            async with websockets.connect(upstream_url, max_size=4 * 1024 * 1024) as upstream:
                async def c2s():
                    while True:
                        msg = await ws.receive()
                        if msg["type"] == "websocket.disconnect":
                            break
                        if msg.get("text") is not None:
                            await upstream.send(msg["text"])
                        elif msg.get("bytes") is not None:
                            await upstream.send(msg["bytes"])

                async def s2c():
                    async for data in upstream:
                        if isinstance(data, bytes):
                            await ws.send_bytes(data)
                        else:
                            await ws.send_text(data)

                t1 = asyncio.create_task(c2s())
                t2 = asyncio.create_task(s2c())
                done, pending = await asyncio.wait({t1, t2}, return_when=asyncio.FIRST_COMPLETED)
                for p in pending:
                    p.cancel()
        except Exception:
            try:
                await ws.close()
            except Exception:
                pass

    return app


def main() -> None:
    parser = argparse.ArgumentParser(description="Run AgileX NERO L1+L2 control daemon")
    parser.add_argument("--config", default=os.environ.get("NERO_CONFIG", ""))
    parser.add_argument("--backend", choices=["hardware", "sim", "mujoco"], default=None)
    parser.add_argument("--scene", default=None, help="MuJoCo XML scene path (for --backend mujoco)")
    parser.add_argument("--channel", default="can0")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8090)
    parser.add_argument("--go2rtc-url", default="http://127.0.0.1:1984")
    parser.add_argument("--camera-stream", default="bench1_cam")
    args = parser.parse_args()

    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s %(levelname)s %(name)s: %(message)s",
    )

    raw_cfg = load_config(args.config)
    safety_cfg = SafetyConfig.model_validate(raw_cfg.get("safety", {}))
    backend_kind = args.backend or raw_cfg.get("backend", "hardware")
    channel = raw_cfg.get("can_channel", args.channel)
    go2rtc_url = raw_cfg.get("go2rtc_url", args.go2rtc_url)
    camera_stream = raw_cfg.get("camera_stream", args.camera_stream)
    host = raw_cfg.get("host", args.host)
    port = int(raw_cfg.get("port", args.port))

    if backend_kind == "hardware":
        backend: NeroBackend = HardwareNeroBackend(channel=channel)
    elif backend_kind == "mujoco":
        from .backend_mujoco import MuJoCoNeroBackend

        scene_path = Path(args.scene) if args.scene else None
        backend = MuJoCoNeroBackend(safety_cfg, scene_path=scene_path)
    else:
        backend = SimNeroBackend(safety_cfg)

    app = create_app(
        backend=backend,
        safety_cfg=safety_cfg,
        go2rtc_url=go2rtc_url,
        camera_stream=camera_stream,
    )
    uvicorn.run(app, host=host, port=port, log_level="info")


if __name__ == "__main__":
    main()
