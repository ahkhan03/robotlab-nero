"""Deterministic L2 safety envelope and STREAM_JS trajectory shaper."""

from __future__ import annotations

import math
from typing import List, Optional, Tuple

from .kinematics import fk_tip_xyz, flange_pose_to_tip_xyz
from .models import FloorMode, SafetyConfig


class SafetyViolation(ValueError):
    """Raised when a commanded target breaches L2 physical safety limits."""


class SafetyGate:
    """Checks every joint, Cartesian, gripper, and streaming command before CAN TX."""

    def __init__(self, cfg: SafetyConfig):
        self.cfg = cfg

    def tip_clearance_m(self, tip_xyz: List[float]) -> float:
        return tip_xyz[2] - self.cfg.z_table_m

    def min_tip_clearance_m(self, floor_mode: FloorMode) -> float:
        if floor_mode == FloorMode.PICK:
            return self.cfg.z_tip_pick_min_m
        return self.cfg.z_tip_normal_min_m

    def max_speed_pct(self, floor_mode: FloorMode) -> int:
        if floor_mode == FloorMode.PICK:
            return self.cfg.max_speed_pick_pct
        return self.cfg.max_speed_normal_pct

    def clamp_speed_pct(self, requested_pct: int, floor_mode: FloorMode) -> int:
        cap = self.max_speed_pct(floor_mode)
        return max(1, min(int(requested_pct), cap))

    def check_joint_limits(self, joints_rad: List[float]) -> None:
        if len(joints_rad) != 7:
            raise SafetyViolation(f"Expected 7 joints, got {len(joints_rad)}")
        for i, q in enumerate(joints_rad):
            if not math.isfinite(q):
                raise SafetyViolation(f"Joint J{i + 1} is non-finite: {q}")
            deg = math.degrees(q)
            lo = self.cfg.joint_min_deg[i]
            hi = self.cfg.joint_max_deg[i]
            if deg < lo or deg > hi:
                raise SafetyViolation(
                    f"Joint J{i + 1}={deg:.2f} deg outside L2 limit [{lo:.1f}, {hi:.1f}] deg"
                )

    def check_workspace_and_floor(
        self,
        flange_pose: List[float],
        floor_mode: FloorMode,
        *,
        allow_park_floor: bool = False,
    ) -> List[float]:
        """Validate flange + orientation-aware tip position against Z-floor and XY box.

        Returns computed `tip_xyz`.
        """
        if len(flange_pose) != 6 or not all(math.isfinite(x) for x in flange_pose):
            raise SafetyViolation(f"Invalid flange pose: {flange_pose}")

        tip_xyz = flange_pose_to_tip_xyz(flange_pose, self.cfg.tip_offset_in_flange_m)
        fx, fy, fz = flange_pose[0], flange_pose[1], flange_pose[2]
        tx, ty, tz = tip_xyz[0], tip_xyz[1], tip_xyz[2]
        clearance = tz - self.cfg.z_table_m

        # 1. Wrist / flange housing clearance (guards sideways wrist orientations)
        if fz < self.cfg.z_flange_min_m:
            raise SafetyViolation(
                f"Flange z={fz:.4f} m below wrist-clearance floor {self.cfg.z_flange_min_m:.4f} m"
            )
        if fz > self.cfg.z_max_m or tz > self.cfg.z_max_m:
            raise SafetyViolation(
                f"Height exceeds ceiling {self.cfg.z_max_m:.3f} m (flange={fz:.3f}, tip={tz:.3f})"
            )

        # 2. Orientation-aware gripper tip Z-floor
        if not allow_park_floor:
            min_clear = self.min_tip_clearance_m(floor_mode)
            if clearance < min_clear:
                raise SafetyViolation(
                    f"Gripper tip clearance {clearance * 1000:.1f} mm (z_tip={tz:.4f} m, "
                    f"z_flange={fz:.4f} m) below {floor_mode.value} floor "
                    f"+{min_clear * 1000:.1f} mm"
                )

        # 3. Bench 1 XY workspace box (check both flange and tip)
        for label, px, py in (("flange", fx, fy), ("tip", tx, ty)):
            if not (self.cfg.x_min_m <= px <= self.cfg.x_max_m):
                raise SafetyViolation(
                    f"{label} x={px:.3f} m outside [{self.cfg.x_min_m:.2f}, {self.cfg.x_max_m:.2f}] m"
                )
            if not (self.cfg.y_min_m <= py <= self.cfg.y_max_m):
                raise SafetyViolation(
                    f"{label} y={py:.3f} m outside [{self.cfg.y_min_m:.2f}, {self.cfg.y_max_m:.2f}] m"
                )

        return tip_xyz

    def check_joints_target(
        self,
        joints_rad: List[float],
        floor_mode: FloorMode,
        *,
        allow_park_floor: bool = False,
    ) -> Tuple[List[float], List[float]]:
        """Full pre-send validation for a joint target: limits + FK floor + XY box."""
        self.check_joint_limits(joints_rad)
        flange, tip = fk_tip_xyz(joints_rad, self.cfg.tip_offset_in_flange_m)
        self.check_workspace_and_floor(flange, floor_mode, allow_park_floor=allow_park_floor)
        return flange, tip

    def check_gripper(self, width_m: float, force_n: float) -> Tuple[float, float]:
        if not (math.isfinite(width_m) and math.isfinite(force_n)):
            raise SafetyViolation("Non-finite gripper command")
        if width_m < self.cfg.gripper_min_m or width_m > self.cfg.gripper_max_m:
            raise SafetyViolation(
                f"Gripper width {width_m:.4f} m outside [{self.cfg.gripper_min_m}, {self.cfg.gripper_max_m}] m"
            )
        if force_n < 0.1 or force_n > self.cfg.gripper_max_force_n:
            raise SafetyViolation(
                f"Gripper force {force_n:.2f} N outside [0.1, {self.cfg.gripper_max_force_n}] N"
            )
        return width_m, force_n


class StreamShaper:
    """50 Hz local STREAM_JS shaper: C2 ramp-in, vel/acc clamp, and live FK Z-floor barrier."""

    def __init__(self, gate: SafetyGate):
        self.gate = gate
        self.cfg = gate.cfg
        self._q_cmd: List[float] = [0.0] * 7
        self._v_cmd: List[float] = [0.0] * 7
        self._elapsed: float = 0.0
        self._active: bool = False

    @property
    def active(self) -> bool:
        return self._active

    def start(self, current_joints_rad: List[float]) -> None:
        self._q_cmd = list(current_joints_rad)
        self._v_cmd = [0.0] * 7
        self._elapsed = 0.0
        self._active = True

    def stop(self) -> None:
        self._active = False
        self._v_cmd = [0.0] * 7

    def step(
        self,
        dt: float,
        *,
        target_q_rad: Optional[List[float]] = None,
        target_dq_rad_s: Optional[List[float]] = None,
        floor_mode: FloorMode = FloorMode.NORMAL,
        stale: bool = False,
    ) -> Tuple[List[float], Optional[str]]:
        """Advance one control tick and return `(safe_q_cmd_rad, clamp_warning)`."""
        if not self._active:
            return list(self._q_cmd), "shaper inactive"

        dt = max(1e-3, min(dt, 0.1))
        self._elapsed += dt

        # C2 smoothstep ramp-in on stream start: 0 -> 1 over stream_ramp_in_s
        ramp_s = max(1e-3, self.cfg.stream_ramp_in_s)
        u = min(1.0, self._elapsed / ramp_s)
        ramp = u * u * u * (10.0 + u * (-15.0 + 6.0 * u))

        max_v = math.radians(self.cfg.stream_max_vel_deg_s) * ramp
        max_a = math.radians(self.cfg.stream_max_acc_deg_s2)

        q_next = list(self._q_cmd)
        v_next = list(self._v_cmd)
        warn: Optional[str] = None

        for i in range(7):
            if stale or (target_q_rad is None and target_dq_rad_s is None):
                v_des = 0.0
            elif target_dq_rad_s is not None:
                v_des = float(target_dq_rad_s[i])
            else:
                # Proportional approach to position target, velocity-capped
                err = float(target_q_rad[i]) - self._q_cmd[i]
                v_des = err / dt

            # Clamp desired velocity & acceleration
            v_des = max(-max_v, min(max_v, v_des))
            dv = max(-max_a * dt, min(max_a * dt, v_des - self._v_cmd[i]))
            vi = self._v_cmd[i] + dv
            qi = self._q_cmd[i] + vi * dt

            # Clamp hard joint soft limits
            lo = math.radians(self.cfg.joint_min_deg[i])
            hi = math.radians(self.cfg.joint_max_deg[i])
            if qi < lo:
                qi = lo
                vi = 0.0
                warn = f"J{i + 1} clamped at lower limit"
            elif qi > hi:
                qi = hi
                vi = 0.0
                warn = f"J{i + 1} clamped at upper limit"

            q_next[i] = qi
            v_next[i] = vi

        # Live FK Z-floor & XY workspace barrier: reject step if it enters forbidden zone
        try:
            self.gate.check_joints_target(q_next, floor_mode)
        except SafetyViolation as exc:
            # Hold previous safe pose and zero velocity
            self._v_cmd = [0.0] * 7
            return list(self._q_cmd), f"barrier hold: {exc}"

        self._q_cmd = q_next
        self._v_cmd = v_next
        return list(self._q_cmd), warn
