"""Lightweight kinematic simulator backend for unit tests and dry-runs."""

from __future__ import annotations

import math
import threading
import time
from typing import List, Optional

from .backend_base import NeroBackend, RawTelemetry
from .kinematics import fk_flange_pose
from .models import SafetyConfig


class SimNeroBackend(NeroBackend):
    """Pure-Python kinematic backend matching real NERO state transitions."""

    name = "sim"

    def __init__(self, cfg: SafetyConfig, start_joints_deg: Optional[List[float]] = None):
        self.cfg = cfg
        init_deg = start_joints_deg if start_joints_deg is not None else cfg.park_joints_deg
        self._lock = threading.Lock()
        self._connected = False
        self._armed = False
        self._joints_rad = [math.radians(x) for x in init_deg]
        self._target_rad = list(self._joints_rad)
        self._speed_pct = 20
        self._motion_status = "REACH_TARGET_POS_SUCCESSFULLY(0x0)"
        self._gripper_width_m = 0.0
        self._gripper_force_n = 0.0
        self._gripper_enabled = True
        self._last_step_t = time.monotonic()

    def _advance_locked(self) -> None:
        now = time.monotonic()
        dt = max(0.0, min(now - self._last_step_t, 0.2))
        self._last_step_t = now
        if not self._armed or dt <= 0.0:
            return
        max_rate = math.radians(120.0 * (self._speed_pct / 100.0))
        max_step = max(math.radians(0.5), max_rate * dt)
        moving = False
        for i in range(7):
            diff = self._target_rad[i] - self._joints_rad[i]
            if abs(diff) > 1e-4:
                moving = True
                if abs(diff) <= max_step:
                    self._joints_rad[i] = self._target_rad[i]
                else:
                    self._joints_rad[i] += math.copysign(max_step, diff)
        self._motion_status = (
            "MOVING" if moving else "REACH_TARGET_POS_SUCCESSFULLY(0x0)"
        )

    def connect(self) -> None:
        with self._lock:
            self._connected = True
            self._last_step_t = time.monotonic()

    def disconnect(self) -> None:
        with self._lock:
            self._connected = False

    def read_telemetry(self) -> RawTelemetry:
        with self._lock:
            self._advance_locked()
            flange = fk_flange_pose(self._joints_rad)
            return RawTelemetry(
                timestamp=time.time(),
                connected=self._connected,
                ready=self._connected,
                armed=self._armed,
                arm_status="NORMAL(0x0)" if self._armed else "JOINT_BRAKE_NOT_RELEASED(0x6)",
                ctrl_mode="CAN_CTRL(0x1)",
                motion_status=self._motion_status,
                faults=[],
                joints_rad=list(self._joints_rad),
                flange_pose=flange,
                gripper_width_m=self._gripper_width_m,
                gripper_force_n=self._gripper_force_n,
                gripper_enabled=self._gripper_enabled,
                gripper_homed=True,
                gripper_mode="width",
                gripper_faults=[],
                gripper_hz=200.0,
                can_hz=200.0,
            )

    def enable(self, timeout_s: float = 6.0) -> bool:
        with self._lock:
            self._armed = True
            self._target_rad = list(self._joints_rad)
            self._last_step_t = time.monotonic()
            return True

    def disable(self, timeout_s: float = 4.0) -> bool:
        with self._lock:
            self._advance_locked()
            self._armed = False
            self._target_rad = list(self._joints_rad)
            return True

    def set_speed_percent(self, speed_pct: int) -> None:
        with self._lock:
            self._speed_pct = max(1, min(100, int(speed_pct)))

    def move_j(self, joints_rad: List[float]) -> None:
        with self._lock:
            self._advance_locked()
            self._target_rad = list(joints_rad)
            self._motion_status = "MOVING"

    def move_p(self, pose: List[float]) -> None:
        # Mock sim records command without full IK solver (unit tests validate SafetyGate)
        with self._lock:
            self._motion_status = "REACH_TARGET_POS_SUCCESSFULLY(0x0)"

    def move_l(self, pose: List[float]) -> None:
        with self._lock:
            self._motion_status = "REACH_TARGET_POS_SUCCESSFULLY(0x0)"

    def move_c(self, start_pose: List[float], mid_pose: List[float], end_pose: List[float]) -> None:
        with self._lock:
            self._motion_status = "REACH_TARGET_POS_SUCCESSFULLY(0x0)"

    def move_js(self, joints_rad: List[float]) -> None:
        with self._lock:
            if self._armed:
                self._joints_rad = list(joints_rad)
                self._target_rad = list(joints_rad)
                self._last_step_t = time.monotonic()

    def hold_current(self) -> None:
        with self._lock:
            self._advance_locked()
            self._target_rad = list(self._joints_rad)
            self._motion_status = "REACH_TARGET_POS_SUCCESSFULLY(0x0)"

    def move_gripper(self, width_m: float, force_n: float = 1.0) -> None:
        with self._lock:
            self._gripper_enabled = True
            self._gripper_width_m = float(width_m)
            self._gripper_force_n = float(force_n) * 0.1

    def disable_gripper(self) -> None:
        with self._lock:
            self._gripper_enabled = False
