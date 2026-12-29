"""Thin L3 Python client for the pi-nero L1+L2 LAN API."""

from __future__ import annotations

import json
import threading
import time
from typing import Any, Dict, List, Optional

import httpx
import websockets.sync.client as ws_sync

from .models import FloorMode, RobotState


class NeroClient:
    """Ergonomic Python client with context-managed lease + background heartbeat."""

    def __init__(
        self,
        base_url: str = "http://192.168.50.102:8090",
        *,
        owner: str = "python-client",
        lease_ttl_s: float = 15.0,
        timeout_s: float = 30.0,
    ):
        self.base_url = base_url.rstrip("/")
        self.owner = owner
        self.lease_ttl_s = lease_ttl_s
        self._http = httpx.Client(base_url=self.base_url, timeout=timeout_s)
        self.token: Optional[str] = None
        self._hb_stop = threading.Event()
        self._hb_thread: Optional[threading.Thread] = None

    def close(self) -> None:
        self.release_lease()
        self._http.close()

    def __enter__(self) -> "NeroClient":
        self.acquire_lease()
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

    def _post(self, path: str, payload: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        r = self._http.post(path, json=payload or {})
        if r.status_code >= 400:
            detail = r.text
            try:
                detail = r.json().get("detail", detail)
            except Exception:
                pass
            raise RuntimeError(f"POST {path} failed ({r.status_code}): {detail}")
        return r.json()

    def state(self) -> RobotState:
        r = self._http.get("/api/state")
        r.raise_for_status()
        return RobotState.model_validate(r.json())

    def acquire_lease(self, *, force: bool = False) -> str:
        data = self._post(
            "/api/lease/acquire",
            {"owner": self.owner, "ttl_s": self.lease_ttl_s, "force": force},
        )
        self.token = data["token"]
        self._hb_stop.clear()
        self._hb_thread = threading.Thread(
            target=self._heartbeat_loop, name="nero-lease-hb", daemon=True
        )
        self._hb_thread.start()
        return self.token

    def _heartbeat_loop(self) -> None:
        interval = max(1.0, self.lease_ttl_s * 0.4)
        while not self._hb_stop.wait(interval):
            tok = self.token
            if not tok:
                return
            try:
                self._http.post("/api/lease/heartbeat", json={"token": tok})
            except Exception:
                pass

    def release_lease(self) -> None:
        self._hb_stop.set()
        if self._hb_thread is not None:
            self._hb_thread.join(timeout=1.0)
            self._hb_thread = None
        if self.token:
            try:
                self._http.post("/api/lease/release", json={"token": self.token})
            except Exception:
                pass
            self.token = None

    def _tok(self) -> str:
        if not self.token:
            raise RuntimeError("No active lease; call acquire_lease() or use `with NeroClient(...)`")
        return self.token

    # --- Mode A ---
    def enable(self) -> RobotState:
        return RobotState.model_validate(self._post("/api/enable", {"token": self._tok()}))

    def disable(self) -> RobotState:
        return RobotState.model_validate(self._post("/api/disable", {"token": self._tok()}))

    def go_ready(self, speed_pct: Optional[int] = None, wait: bool = True) -> RobotState:
        payload: Dict[str, Any] = {"token": self._tok(), "wait": wait}
        if speed_pct is not None:
            payload["speed_pct"] = speed_pct
        return RobotState.model_validate(self._post("/api/ready", payload))

    def park(self, disarm: bool = True) -> RobotState:
        return RobotState.model_validate(
            self._post("/api/park", {"token": self.token, "disarm": disarm})
        )

    def hold(self) -> RobotState:
        return RobotState.model_validate(self._post("/api/hold"))

    def estop(self) -> RobotState:
        return RobotState.model_validate(self._post("/api/estop"))

    def clear_estop(self) -> RobotState:
        return RobotState.model_validate(self._post("/api/clear_estop", {"token": self._tok()}))

    # --- Mode B ---
    def move_j(
        self,
        *,
        joints_deg: Optional[List[float]] = None,
        joints_rad: Optional[List[float]] = None,
        speed_pct: int = 20,
        floor_mode: FloorMode = FloorMode.NORMAL,
        wait: bool = True,
        timeout_s: float = 15.0,
    ) -> RobotState:
        return RobotState.model_validate(
            self._post(
                "/api/move_j",
                {
                    "token": self._tok(),
                    "joints_deg": joints_deg,
                    "joints_rad": joints_rad,
                    "speed_pct": speed_pct,
                    "floor_mode": floor_mode.value,
                    "wait": wait,
                    "timeout_s": timeout_s,
                },
            )
        )

    def move_p(
        self,
        pose: List[float],
        *,
        speed_pct: int = 20,
        floor_mode: FloorMode = FloorMode.NORMAL,
        wait: bool = True,
    ) -> RobotState:
        return RobotState.model_validate(
            self._post(
                "/api/move_p",
                {
                    "token": self._tok(),
                    "pose": pose,
                    "speed_pct": speed_pct,
                    "floor_mode": floor_mode.value,
                    "wait": wait,
                },
            )
        )

    def move_l(
        self,
        pose: List[float],
        *,
        speed_pct: int = 20,
        floor_mode: FloorMode = FloorMode.NORMAL,
        wait: bool = True,
    ) -> RobotState:
        return RobotState.model_validate(
            self._post(
                "/api/move_l",
                {
                    "token": self._tok(),
                    "pose": pose,
                    "speed_pct": speed_pct,
                    "floor_mode": floor_mode.value,
                    "wait": wait,
                },
            )
        )

    def move_c(
        self,
        mid_pose: List[float],
        end_pose: List[float],
        *,
        speed_pct: int = 20,
        floor_mode: FloorMode = FloorMode.NORMAL,
        wait: bool = True,
    ) -> RobotState:
        return RobotState.model_validate(
            self._post(
                "/api/move_c",
                {
                    "token": self._tok(),
                    "mid_pose": mid_pose,
                    "end_pose": end_pose,
                    "speed_pct": speed_pct,
                    "floor_mode": floor_mode.value,
                    "wait": wait,
                },
            )
        )

    def gripper(self, width_m: float, force_n: float = 1.0, wait_s: float = 0.0) -> RobotState:
        return RobotState.model_validate(
            self._post(
                "/api/gripper",
                {
                    "token": self._tok(),
                    "width_m": width_m,
                    "force_n": force_n,
                    "wait_s": wait_s,
                },
            )
        )

    # --- Mode C: Guarded 50 Hz STREAM_JS helper ---
    def open_stream(self) -> "NeroStreamSession":
        ws_url = self.base_url.replace("http://", "ws://").replace("https://", "wss://")
        return NeroStreamSession(f"{ws_url}/ws/stream", self._tok())


class NeroStreamSession:
    """Synchronous WebSocket wrapper for 50 Hz guarded STREAM_JS targets."""

    def __init__(self, ws_url: str, token: str):
        self.ws_url = ws_url
        self.token = token
        self._ws = None

    def __enter__(self) -> "NeroStreamSession":
        self._ws = ws_sync.connect(self.ws_url)
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        if self._ws is not None:
            self._ws.close()
            self._ws = None

    def send(
        self,
        *,
        joints_deg: Optional[List[float]] = None,
        joints_rad: Optional[List[float]] = None,
        dq_deg_s: Optional[List[float]] = None,
        gripper_width_m: Optional[float] = None,
        floor_mode: FloorMode = FloorMode.NORMAL,
    ) -> Dict[str, Any]:
        assert self._ws is not None
        payload: Dict[str, Any] = {
            "token": self.token,
            "floor_mode": floor_mode.value,
        }
        if joints_deg is not None:
            payload["joints_deg"] = joints_deg
        if joints_rad is not None:
            payload["joints_rad"] = joints_rad
        if dq_deg_s is not None:
            payload["dq_deg_s"] = dq_deg_s
        if gripper_width_m is not None:
            payload["gripper_width_m"] = gripper_width_m
        self._ws.send(json.dumps(payload))
        return json.loads(self._ws.recv())
