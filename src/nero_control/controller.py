"""L2 deterministic controller: single-writer lease, watchdog, safety gate, and 50 Hz STREAM_JS."""

from __future__ import annotations

import collections
import logging
import math
import secrets
import threading
import time
from typing import Deque, Dict, List, Optional, Tuple

from .backend_base import NeroBackend
from .kinematics import flange_pose_to_tip_xyz
from .models import (
    ControlMode,
    FloorMode,
    GripperState,
    LeaseInfo,
    PublicLeaseInfo,
    RobotState,
    SafetyConfig,
)
from .safety import SafetyGate, SafetyViolation, StreamShaper

log = logging.getLogger(__name__)


class LeaseError(PermissionError):
    """Raised when a mutating request lacks a valid active lease."""


class ControllerStateError(RuntimeError):
    """Raised when an operation is invalid in the current controller mode."""


class NeroController:
    """Thread-safe L2 supervisor owning one L1 backend."""

    def __init__(self, backend: NeroBackend, cfg: Optional[SafetyConfig] = None):
        self.backend = backend
        self.cfg = cfg or SafetyConfig()
        self.gate = SafetyGate(self.cfg)
        self.shaper = StreamShaper(self.gate)

        self._lock = threading.RLock()
        self._motion_lock = threading.Lock()
        self._abort_event = threading.Event()
        self._stop_event = threading.Event()

        self._mode: ControlMode = ControlMode.DISARMED
        self._floor_mode: FloorMode = FloorMode.NORMAL
        self._lease: Optional[LeaseInfo] = None
        self._last_error: Optional[str] = None
        self._events: Deque[Dict[str, object]] = collections.deque(maxlen=100)

        # STREAM_JS shared target buffer (protected by _lock)
        self._stream_active = False
        self._stream_target_q: Optional[List[float]] = None
        self._stream_target_dq: Optional[List[float]] = None
        self._stream_floor_mode: FloorMode = FloorMode.NORMAL
        self._stream_last_rx: float = 0.0
        self._stream_hz_actual: float = 0.0

        self._supervisor_thread: Optional[threading.Thread] = None

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------
    def start(self) -> None:
        self.backend.connect()
        t = self.backend.read_telemetry()
        with self._lock:
            self._mode = ControlMode.IDLE if t.armed else ControlMode.DISARMED
        self._record("info", f"Connected backend={self.backend.name}, armed={t.armed}")
        self._stop_event.clear()
        self._supervisor_thread = threading.Thread(
            target=self._supervisor_loop, name="nero-l2-supervisor", daemon=True
        )
        self._supervisor_thread.start()

    def stop(self) -> None:
        self._record("info", "Controller shutting down cleanly")
        self._abort_event.set()
        self._stop_event.set()
        if self._supervisor_thread is not None:
            self._supervisor_thread.join(timeout=2.0)
        with self._lock:
            self._stream_active = False
            self.shaper.stop()
        try:
            t = self.backend.read_telemetry()
            if t.connected and t.armed:
                self.backend.hold_current()
        except Exception:
            pass
        self.backend.disconnect()

    def _record(self, level: str, msg: str) -> None:
        entry = {"ts": round(time.time(), 3), "level": level, "msg": msg}
        with self._lock:
            self._events.append(entry)
            if level in ("warn", "error"):
                self._last_error = msg
        log.log(
            logging.ERROR if level == "error" else logging.WARNING if level == "warn" else logging.INFO,
            msg,
        )

    def get_events(self, limit: int = 50) -> List[Dict[str, object]]:
        with self._lock:
            return list(self._events)[-limit:]

    # ------------------------------------------------------------------
    # Lease & Watchdog
    # ------------------------------------------------------------------
    def _expire_lease_locked(self, now: float) -> bool:
        if self._lease is not None and now >= self._lease.expires_at:
            owner = self._lease.owner
            self._lease = None
            self._record("warn", f"Lease expired for '{owner}' (watchdog)")
            return True
        return False

    def acquire_lease(self, owner: str, ttl_s: float = 15.0, force: bool = False) -> LeaseInfo:
        now = time.time()
        with self._lock:
            self._expire_lease_locked(now)
            if self._lease is not None and not force and self._lease.owner != owner:
                raise LeaseError(
                    f"Lease currently held by '{self._lease.owner}' "
                    f"({max(0.0, self._lease.expires_at - now):.1f}s remaining); pass force=true to preempt"
                )
            if self._lease is not None and force and self._lease.owner != owner:
                self._record("warn", f"Lease preempted from '{self._lease.owner}' by '{owner}'")
                if self._stream_active:
                    self._stop_stream_locked("lease preempted")
            token = secrets.token_urlsafe(18)
            self._lease = LeaseInfo(
                owner=owner,
                token=token,
                acquired_at=now,
                expires_at=now + ttl_s,
                ttl_s=ttl_s,
            )
            self._record("info", f"Lease acquired by '{owner}' (ttl={ttl_s:.0f}s)")
            return self._lease

    def heartbeat_lease(self, token: str) -> PublicLeaseInfo:
        now = time.time()
        with self._lock:
            self._expire_lease_locked(now)
            if self._lease is None or self._lease.token != token:
                raise LeaseError("Invalid or expired lease token")
            self._lease.expires_at = now + self._lease.ttl_s
            return PublicLeaseInfo(
                owner=self._lease.owner,
                acquired_at=self._lease.acquired_at,
                expires_at=self._lease.expires_at,
                ttl_s=self._lease.ttl_s,
                remaining_s=max(0.0, self._lease.expires_at - now),
            )

    def release_lease(self, token: str) -> None:
        now = time.time()
        with self._lock:
            self._expire_lease_locked(now)
            if self._lease is None or self._lease.token != token:
                raise LeaseError("Invalid or expired lease token")
            owner = self._lease.owner
            if self._stream_active:
                self._stop_stream_locked("lease released")
            self._lease = None
            self._record("info", f"Lease released by '{owner}'")

    def _require_lease_locked(self, token: str) -> LeaseInfo:
        now = time.time()
        self._expire_lease_locked(now)
        if self._lease is None:
            raise LeaseError("No active motion lease; acquire a lease first")
        if self._lease.token != token:
            raise LeaseError(f"Lease token mismatch (held by '{self._lease.owner}')")
        self._lease.expires_at = now + self._lease.ttl_s
        return self._lease

    # ------------------------------------------------------------------
    # Telemetry Snapshot
    # ------------------------------------------------------------------
    def get_state(self) -> RobotState:
        t = self.backend.read_telemetry()
        now = time.time()
        tip_xyz = flange_pose_to_tip_xyz(t.flange_pose, self.cfg.tip_offset_in_flange_m)
        clearance = self.gate.tip_clearance_m(tip_xyz)
        with self._lock:
            self._expire_lease_locked(now)
            pub_lease = None
            if self._lease is not None:
                pub_lease = PublicLeaseInfo(
                    owner=self._lease.owner,
                    acquired_at=self._lease.acquired_at,
                    expires_at=self._lease.expires_at,
                    ttl_s=self._lease.ttl_s,
                    remaining_s=round(max(0.0, self._lease.expires_at - now), 2),
                )
            # Keep mode consistent if hardware disarmed externally
            if not t.armed and self._mode not in (ControlMode.ESTOPPED, ControlMode.PARKING):
                self._mode = ControlMode.DISARMED
            elif t.armed and self._mode == ControlMode.DISARMED:
                self._mode = ControlMode.IDLE
            mode = self._mode
            floor_mode = self._floor_mode
            last_error = self._last_error
            stream_active = self._stream_active
            stream_hz = self._stream_hz_actual

        return RobotState(
            timestamp=t.timestamp,
            backend=self.backend.name,
            connected=t.connected,
            ready=t.ready,
            armed=t.armed,
            mode=mode,
            floor_mode=floor_mode,
            arm_status=t.arm_status,
            ctrl_mode=t.ctrl_mode,
            motion_status=t.motion_status,
            faults=t.faults,
            joints_rad=[round(x, 6) for x in t.joints_rad],
            joints_deg=[round(math.degrees(x), 3) for x in t.joints_rad],
            flange_pose=[round(x, 6) for x in t.flange_pose],
            tip_xyz=[round(x, 6) for x in tip_xyz],
            tip_z_clearance_m=round(clearance, 5),
            gripper=GripperState(
                width_m=round(t.gripper_width_m, 5),
                force_n=round(t.gripper_force_n, 4),
                enabled=t.gripper_enabled,
                homed=t.gripper_homed,
                mode=t.gripper_mode,
                faults=t.gripper_faults,
                hz=round(t.gripper_hz, 1),
            ),
            lease=pub_lease,
            last_error=last_error,
            stream_active=stream_active,
            stream_hz_actual=round(stream_hz, 1),
            can_hz=round(t.can_hz, 1),
        )

    # ------------------------------------------------------------------
    # Mode A: Lifecycle, Preemptive Hold/E-Stop, Ready, Slow Park
    # ------------------------------------------------------------------
    def hold(self, reason: str = "operator hold") -> RobotState:
        """Preemptive safe halt (no lease required): stops stream/PTP and holds pose."""
        self._abort_event.set()
        with self._lock:
            if self._stream_active:
                self._stop_stream_locked(reason)
        t = self.backend.read_telemetry()
        if t.connected and t.armed:
            self.backend.hold_current()
            with self._lock:
                self._mode = ControlMode.IDLE
        self._record("warn", f"HOLD triggered: {reason}")
        return self.get_state()

    def estop(self, reason: str = "operator estop") -> RobotState:
        """Preemptive E-Stop (no lease required): halts motion, drops lease, enters ESTOPPED."""
        self._abort_event.set()
        with self._lock:
            if self._stream_active:
                self._stop_stream_locked(reason)
            self._lease = None
            self._mode = ControlMode.ESTOPPED
        t = self.backend.read_telemetry()
        if t.connected and t.armed:
            self.backend.hold_current()
        self._record("error", f"E-STOP triggered: {reason}")
        return self.get_state()

    def clear_estop(self, token: str) -> RobotState:
        with self._lock:
            self._require_lease_locked(token)
            t = self.backend.read_telemetry()
            self._mode = ControlMode.IDLE if t.armed else ControlMode.DISARMED
            self._abort_event.clear()
        self._record("info", "E-STOP cleared")
        return self.get_state()

    def enable(self, token: str) -> RobotState:
        with self._lock:
            self._require_lease_locked(token)
            if self._mode == ControlMode.ESTOPPED:
                raise ControllerStateError("Controller is ESTOPPED; clear E-STOP before enabling")
        with self._motion_lock:
            self._abort_event.clear()
            ok = self.backend.enable(timeout_s=6.0)
            if not ok:
                self._record("error", "Enable timed out waiting for brake release")
                raise ControllerStateError("Failed to enable arm (brakes did not release)")
            with self._lock:
                self._mode = ControlMode.IDLE
            self._record("info", "Arm ENABLED (brakes released)")
        return self.get_state()

    def disable(self, token: str) -> RobotState:
        with self._lock:
            self._require_lease_locked(token)
            if self._stream_active:
                self._stop_stream_locked("disable requested")
        with self._motion_lock:
            ok = self.backend.disable(timeout_s=4.0)
            if not ok:
                self._record("warn", "Disable timed out waiting for brake lock")
            with self._lock:
                self._mode = ControlMode.DISARMED
            self._record("info", "Arm DISABLED (brakes locked)")
        return self.get_state()

    def set_floor_mode(self, token: str, floor_mode: FloorMode) -> RobotState:
        with self._lock:
            self._require_lease_locked(token)
            self._floor_mode = floor_mode
        self._record("info", f"Floor mode set to {floor_mode.value}")
        return self.get_state()

    def _wait_joints_settled(
        self, target_rad: List[float], tol_deg: float = 1.5, timeout_s: float = 15.0
    ) -> Tuple[float, float]:
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout_s:
            if self._abort_event.is_set():
                raise ControllerStateError("Motion aborted by hold/estop")
            t = self.backend.read_telemetry()
            errs = [abs(math.degrees(a - b)) for a, b in zip(t.joints_rad, target_rad)]
            if max(errs) <= tol_deg:
                return max(errs), time.monotonic() - t0
            time.sleep(0.05)
        t = self.backend.read_telemetry()
        errs = [abs(math.degrees(a - b)) for a, b in zip(t.joints_rad, target_rad)]
        return max(errs), time.monotonic() - t0

    def _wait_pose_settled(
        self, target_pose: List[float], tol_m: float = 0.005, timeout_s: float = 15.0
    ) -> Tuple[float, float]:
        t0 = time.monotonic()
        # Allow a tiny grace period for firmware to start moving
        time.sleep(0.15)
        while time.monotonic() - t0 < timeout_s:
            if self._abort_event.is_set():
                raise ControllerStateError("Motion aborted by hold/estop")
            t = self.backend.read_telemetry()
            pos_err = math.sqrt(
                sum((a - b) ** 2 for a, b in zip(t.flange_pose[:3], target_pose[:3]))
            )
            if pos_err <= tol_m or (
                self.backend.name == "sim"
                and "REACH_TARGET_POS_SUCCESSFULLY" in t.motion_status
            ):
                return pos_err, time.monotonic() - t0
            time.sleep(0.05)
        t = self.backend.read_telemetry()
        pos_err = math.sqrt(
            sum((a - b) ** 2 for a, b in zip(t.flange_pose[:3], target_pose[:3]))
        )
        return pos_err, time.monotonic() - t0

    def go_ready(self, token: str, speed_pct: Optional[int] = None, wait: bool = True) -> RobotState:
        target_rad = [math.radians(x) for x in self.cfg.ready_joints_deg]
        spd = speed_pct if speed_pct is not None else self.cfg.ready_speed_pct
        return self.move_j(
            token,
            joints_rad=target_rad,
            speed_pct=spd,
            floor_mode=FloorMode.NORMAL,
            wait=wait,
            timeout_s=15.0,
        )

    def park(self, token: Optional[str] = None, disarm: bool = True) -> RobotState:
        """Two-stage slow park: close gripper -> pre-park (15%) -> slow descent (5%) -> disarm."""
        with self._lock:
            if self._stream_active:
                self._stop_stream_locked("park requested")
            # Park is allowed preemptively (even without lease) as a safe-landing action
            if self._lease is not None and token is not None and self._lease.token == token:
                self._lease.expires_at = time.time() + self._lease.ttl_s
            self._mode = ControlMode.PARKING

        with self._motion_lock:
            self._abort_event.clear()
            try:
                t = self.backend.read_telemetry()
                if not t.armed:
                    self._record("info", "Park requested while already disarmed")
                    with self._lock:
                        self._mode = ControlMode.DISARMED
                    return self.get_state()

                # Close gripper cleanly before descending toward tabletop
                if t.gripper_width_m > 0.003:
                    self.backend.move_gripper(0.0, 1.0)
                    time.sleep(1.0)

                pre_deg = [
                    p + d for p, d in zip(self.cfg.park_joints_deg, self.cfg.pre_park_delta_deg)
                ]
                pre_rad = [math.radians(x) for x in pre_deg]
                park_rad = [math.radians(x) for x in self.cfg.park_joints_deg]

                # Validate pre-park against normal floor, park against joint limits + wrist guard
                self.gate.check_joints_target(pre_rad, FloorMode.NORMAL)
                self.gate.check_joints_target(park_rad, FloorMode.PICK, allow_park_floor=True)

                self._record("info", f"Parking stage 1: pre-park at {self.cfg.pre_park_speed_pct}%")
                self.backend.set_speed_percent(self.cfg.pre_park_speed_pct)
                self.backend.move_j(pre_rad)
                self._wait_joints_settled(pre_rad, tol_deg=1.5, timeout_s=15.0)

                self._record("info", f"Parking stage 2: slow descent at {self.cfg.park_descent_speed_pct}%")
                self.backend.set_speed_percent(self.cfg.park_descent_speed_pct)
                self.backend.move_j(park_rad)
                self._wait_joints_settled(park_rad, tol_deg=1.0, timeout_s=18.0)

                if disarm:
                    self.backend.disable(timeout_s=4.0)
                    with self._lock:
                        self._mode = ControlMode.DISARMED
                    self._record("info", "Parked and DISARMED cleanly")
                else:
                    with self._lock:
                        self._mode = ControlMode.IDLE
                    self._record("info", "Parked cleanly (left armed)")
            except Exception as exc:
                with self._lock:
                    t2 = self.backend.read_telemetry()
                    self._mode = ControlMode.IDLE if t2.armed else ControlMode.DISARMED
                self._record("error", f"Park failed: {exc}")
                raise
        return self.get_state()

    # ------------------------------------------------------------------
    # Mode B: Guarded Firmware PTP / Cartesian / Gripper Moves
    # ------------------------------------------------------------------
    def _prepare_motion_locked(self, token: str, floor_mode: FloorMode) -> None:
        self._require_lease_locked(token)
        if self._mode == ControlMode.ESTOPPED:
            raise ControllerStateError("Controller is ESTOPPED")
        if self._stream_active:
            self._stop_stream_locked("switching to PTP move")
        t = self.backend.read_telemetry()
        if not t.armed:
            raise ControllerStateError("Arm is disarmed; call enable() first")
        self._floor_mode = floor_mode
        self._mode = ControlMode.MOVING_PTP

    def move_j(
        self,
        token: str,
        *,
        joints_rad: Optional[List[float]] = None,
        joints_deg: Optional[List[float]] = None,
        speed_pct: int = 20,
        floor_mode: FloorMode = FloorMode.NORMAL,
        wait: bool = True,
        timeout_s: float = 15.0,
    ) -> RobotState:
        if joints_rad is None and joints_deg is None:
            raise SafetyViolation("Provide either joints_rad or joints_deg")
        q_rad = list(joints_rad) if joints_rad is not None else [math.radians(x) for x in joints_deg]  # type: ignore[arg-type]

        # Pre-send L2 safety check (joint limits + FK tip Z-floor + wrist floor + XY box)
        self.gate.check_joints_target(q_rad, floor_mode)
        clamped_spd = self.gate.clamp_speed_pct(speed_pct, floor_mode)

        with self._lock:
            self._prepare_motion_locked(token, floor_mode)

        with self._motion_lock:
            self._abort_event.clear()
            try:
                self.backend.set_speed_percent(clamped_spd)
                self.backend.move_j(q_rad)
                if wait:
                    err, dt = self._wait_joints_settled(q_rad, tol_deg=1.5, timeout_s=timeout_s)
                    self._record(
                        "info",
                        f"move_j done in {dt:.2f}s (max_err={err:.2f} deg, spd={clamped_spd}%)",
                    )
            finally:
                with self._lock:
                    if self._mode == ControlMode.MOVING_PTP:
                        self._mode = ControlMode.IDLE
        return self.get_state()

    def move_p(
        self,
        token: str,
        pose: List[float],
        *,
        speed_pct: int = 20,
        floor_mode: FloorMode = FloorMode.NORMAL,
        wait: bool = True,
        timeout_s: float = 15.0,
    ) -> RobotState:
        self.gate.check_workspace_and_floor(pose, floor_mode)
        clamped_spd = self.gate.clamp_speed_pct(speed_pct, floor_mode)

        with self._lock:
            self._prepare_motion_locked(token, floor_mode)

        with self._motion_lock:
            self._abort_event.clear()
            try:
                self.backend.set_speed_percent(clamped_spd)
                self.backend.move_p(pose)
                if wait:
                    err, dt = self._wait_pose_settled(pose, tol_m=0.005, timeout_s=timeout_s)
                    self._record("info", f"move_p done in {dt:.2f}s (err={err * 1000:.1f} mm)")
            finally:
                with self._lock:
                    if self._mode == ControlMode.MOVING_PTP:
                        self._mode = ControlMode.IDLE
        return self.get_state()

    def move_l(
        self,
        token: str,
        pose: List[float],
        *,
        speed_pct: int = 20,
        floor_mode: FloorMode = FloorMode.NORMAL,
        wait: bool = True,
        timeout_s: float = 15.0,
    ) -> RobotState:
        self.gate.check_workspace_and_floor(pose, floor_mode)
        clamped_spd = self.gate.clamp_speed_pct(speed_pct, floor_mode)

        with self._lock:
            self._prepare_motion_locked(token, floor_mode)

        with self._motion_lock:
            self._abort_event.clear()
            try:
                self.backend.set_speed_percent(clamped_spd)
                self.backend.move_l(pose)
                if wait:
                    err, dt = self._wait_pose_settled(pose, tol_m=0.005, timeout_s=timeout_s)
                    self._record("info", f"move_l done in {dt:.2f}s (err={err * 1000:.1f} mm)")
            finally:
                with self._lock:
                    if self._mode == ControlMode.MOVING_PTP:
                        self._mode = ControlMode.IDLE
        return self.get_state()

    def move_c(
        self,
        token: str,
        mid_pose: List[float],
        end_pose: List[float],
        *,
        speed_pct: int = 20,
        floor_mode: FloorMode = FloorMode.NORMAL,
        wait: bool = True,
        timeout_s: float = 15.0,
    ) -> RobotState:
        self.gate.check_workspace_and_floor(mid_pose, floor_mode)
        self.gate.check_workspace_and_floor(end_pose, floor_mode)
        clamped_spd = self.gate.clamp_speed_pct(speed_pct, floor_mode)

        with self._lock:
            self._prepare_motion_locked(token, floor_mode)

        with self._motion_lock:
            self._abort_event.clear()
            try:
                # Auto-inject live settled flange pose as start_pose (NERO firmware quirk)
                start_pose = list(self.backend.read_telemetry().flange_pose)
                self.backend.set_speed_percent(clamped_spd)
                self.backend.move_c(start_pose, mid_pose, end_pose)
                if wait:
                    err, dt = self._wait_pose_settled(end_pose, tol_m=0.008, timeout_s=timeout_s)
                    self._record("info", f"move_c done in {dt:.2f}s (err={err * 1000:.1f} mm)")
            finally:
                with self._lock:
                    if self._mode == ControlMode.MOVING_PTP:
                        self._mode = ControlMode.IDLE
        return self.get_state()

    def move_gripper(
        self, token: str, width_m: float, force_n: float = 1.0, wait_s: float = 0.0
    ) -> RobotState:
        w, f = self.gate.check_gripper(width_m, force_n)
        with self._lock:
            self._require_lease_locked(token)
            if self._mode == ControlMode.ESTOPPED:
                raise ControllerStateError("Controller is ESTOPPED")
        self.backend.move_gripper(w, f)
        self._record("info", f"gripper -> {w * 1000:.1f} mm @ {f:.2f} N")
        if wait_s > 0:
            time.sleep(min(wait_s, 5.0))
        return self.get_state()

    # ------------------------------------------------------------------
    # Mode C: Guarded 50 Hz STREAM_JS
    # ------------------------------------------------------------------
    def _stop_stream_locked(self, reason: str) -> None:
        if self._stream_active:
            self._stream_active = False
            self.shaper.stop()
            self._stream_target_q = None
            self._stream_target_dq = None
            self._stream_hz_actual = 0.0
            if self._mode == ControlMode.STREAM_JS:
                self._mode = ControlMode.IDLE
            self._record("info", f"STREAM_JS stopped ({reason})")

    def push_stream_target(
        self,
        token: str,
        *,
        joints_rad: Optional[List[float]] = None,
        joints_deg: Optional[List[float]] = None,
        dq_deg_s: Optional[List[float]] = None,
        gripper_width_m: Optional[float] = None,
        gripper_force_n: float = 1.0,
        floor_mode: FloorMode = FloorMode.NORMAL,
    ) -> None:
        if joints_rad is None and joints_deg is None and dq_deg_s is None:
            raise SafetyViolation("Stream target needs joints_rad, joints_deg, or dq_deg_s")

        q_rad = None
        dq_rad_s = None
        if joints_rad is not None:
            if len(joints_rad) != 7:
                raise SafetyViolation("Expected 7 joints_rad")
            q_rad = [float(x) for x in joints_rad]
        elif joints_deg is not None:
            if len(joints_deg) != 7:
                raise SafetyViolation("Expected 7 joints_deg")
            q_rad = [math.radians(x) for x in joints_deg]
        elif dq_deg_s is not None:
            if len(dq_deg_s) != 7:
                raise SafetyViolation("Expected 7 dq_deg_s")
            dq_rad_s = [math.radians(x) for x in dq_deg_s]

        with self._lock:
            self._require_lease_locked(token)
            if self._mode in (ControlMode.ESTOPPED, ControlMode.PARKING):
                raise ControllerStateError(f"Cannot stream in mode {self._mode.value}")
            t = self.backend.read_telemetry()
            if not t.armed:
                raise ControllerStateError("Arm is disarmed; enable before streaming")

            if not self._stream_active:
                self.shaper.start(t.joints_rad)
                self._stream_active = True
                self._mode = ControlMode.STREAM_JS
                self._record("info", "STREAM_JS started (C2 ramp-in active)")

            self._stream_target_q = q_rad
            self._stream_target_dq = dq_rad_s
            self._stream_floor_mode = floor_mode
            self._floor_mode = floor_mode
            self._stream_last_rx = time.monotonic()

        if gripper_width_m is not None:
            w, f = self.gate.check_gripper(gripper_width_m, gripper_force_n)
            self.backend.move_gripper(w, f)

    def stop_stream(self, token: Optional[str] = None) -> RobotState:
        with self._lock:
            if token is not None:
                self._require_lease_locked(token)
            self._stop_stream_locked("client stop")
        t = self.backend.read_telemetry()
        if t.connected and t.armed:
            self.backend.hold_current()
        return self.get_state()

    def _supervisor_loop(self) -> None:
        period = 1.0 / max(10.0, self.cfg.stream_hz)
        last_tick = time.monotonic()
        last_warn_t = 0.0

        while not self._stop_event.is_set():
            now_wall = time.time()
            now = time.monotonic()
            dt = now - last_tick
            last_tick = now

            cmd_to_send: Optional[List[float]] = None
            hold_after_stop = False

            with self._lock:
                expired = self._expire_lease_locked(now_wall)
                if expired and self._stream_active:
                    self._stop_stream_locked("lease expired")
                    hold_after_stop = True

                if self._stream_active:
                    stale = (now - self._stream_last_rx) > self.cfg.stream_stale_timeout_s
                    q_cmd, warn = self.shaper.step(
                        dt,
                        target_q_rad=self._stream_target_q,
                        target_dq_rad_s=self._stream_target_dq,
                        floor_mode=self._stream_floor_mode,
                        stale=stale,
                    )
                    cmd_to_send = q_cmd
                    self._stream_hz_actual = 1.0 / max(dt, 1e-4)

                    if warn and (now - last_warn_t) > 1.0:
                        self._record("warn", f"STREAM_JS {warn}")
                        last_warn_t = now

                    if stale and max(abs(v) for v in self.shaper._v_cmd) < 1e-3:
                        self._stop_stream_locked("watchdog stale packet timeout")
                        hold_after_stop = True

            if cmd_to_send is not None:
                try:
                    self.backend.move_js(cmd_to_send)
                except Exception as exc:
                    self._record("error", f"move_js TX failed: {exc}")
                    with self._lock:
                        self._stop_stream_locked("tx error")
            elif hold_after_stop:
                try:
                    self.backend.hold_current()
                except Exception:
                    pass

            sleep_s = period - (time.monotonic() - now)
            if sleep_s > 0:
                self._stop_event.wait(sleep_s)
