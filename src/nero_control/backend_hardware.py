"""L1 Hardware backend for AgileX NERO 7-DOF arm + AGX claw gripper over SocketCAN."""

from __future__ import annotations

import logging
import threading
import time
from typing import Any, List, Optional

from .backend_base import NeroBackend, RawTelemetry

log = logging.getLogger(__name__)


class HardwareNeroBackend(NeroBackend):
    """Exclusive CAN bus owner wrapping `pyAgxArm` + `AGX_GRIPPER`."""

    name = "hardware"

    def __init__(self, channel: str = "can0", interface: str = "socketcan"):
        self.channel = channel
        self.interface = interface
        self._lock = threading.RLock()
        self._robot: Any = None
        self._effector: Any = None
        self._connected = False
        self._ready = False
        self._last_motion_mode: Optional[str] = None

    def connect(self) -> None:
        from pyAgxArm import AgxArmFactory, create_agx_arm_config

        with self._lock:
            if self._connected:
                return
            cfg = create_agx_arm_config(
                robot="nero",
                comm="can",
                channel=self.channel,
                interface=self.interface,
            )
            self._robot = AgxArmFactory.create_arm(cfg)
            self._effector = self._robot.init_effector(
                self._robot.OPTIONS.EFFECTOR.AGX_GRIPPER
            )
            self._robot.connect()
            self._connected = True

            # Full-frame startup readiness gate:
            # Wait until arm_status, flange_pose (non-zero), joints, and gripper_status
            # have ALL arrived so we never read partial/zero-initialized frames.
            deadline = time.monotonic() + 5.0
            while time.monotonic() < deadline:
                st = self._robot.get_arm_status()
                j = self._robot.get_joint_angles()
                fp = self._robot.get_flange_pose()
                gs = self._effector.get_gripper_status()
                if (
                    st is not None
                    and j is not None
                    and fp is not None
                    and any(abs(v) > 1e-4 for v in fp.msg[:3])
                    and gs is not None
                ):
                    time.sleep(0.25)  # allow J5-J7 + second CAN cycle to settle
                    self._ready = True
                    log.info("NERO CAN telemetry live and fully populated on %s", self.channel)
                    return
                time.sleep(0.05)

            raise RuntimeError(
                f"Timed out waiting for full NERO CAN telemetry on {self.channel}"
            )

    def disconnect(self) -> None:
        with self._lock:
            if self._robot is not None:
                try:
                    self._robot.disconnect()
                    log.info("NERO CAN disconnected cleanly (%s)", self.channel)
                except Exception as exc:
                    log.warning("Error during NERO disconnect: %s", exc)
            self._connected = False
            self._ready = False
            self._robot = None
            self._effector = None
            self._last_motion_mode = None

    def read_telemetry(self) -> RawTelemetry:
        with self._lock:
            if not self._connected or self._robot is None:
                return RawTelemetry(
                    timestamp=time.time(),
                    connected=False,
                    ready=False,
                    armed=False,
                    arm_status="DISCONNECTED",
                    ctrl_mode="NONE",
                    motion_status="UNKNOWN",
                )

            st = self._robot.get_arm_status()
            j = self._robot.get_joint_angles()
            fp = self._robot.get_flange_pose()
            gs = self._effector.get_gripper_status() if self._effector else None

            arm_status_str = str(st.msg.arm_status) if st else "UNKNOWN"
            ctrl_mode_str = str(st.msg.ctrl_mode) if st else "UNKNOWN"
            motion_status_str = str(st.msg.motion_status) if st else "UNKNOWN"
            can_hz = float(st.hz) if st else 0.0

            faults: List[str] = []
            if st and getattr(st.msg, "err_status", None) is not None:
                err = st.msg.err_status
                for idx in range(1, 8):
                    if getattr(err, f"joint_{idx}_angle_limit", False):
                        faults.append(f"J{idx}_angle_limit")
                    if getattr(err, f"communication_status_joint_{idx}", False):
                        faults.append(f"J{idx}_comm_err")

            armed = (
                st is not None
                and "JOINT_BRAKE_NOT_RELEASED" not in arm_status_str
                and "EMERGENCY_STOP" not in arm_status_str
            )

            joints_rad = [float(x) for x in j.msg] if j is not None else [0.0] * 7
            flange_pose = [float(x) for x in fp.msg] if fp is not None else [0.0] * 6

            g_faults: List[str] = []
            g_width = 0.0
            g_force = 0.0
            g_en = False
            g_homed = False
            g_mode = "width"
            g_hz = 0.0
            if gs is not None:
                g_width = float(gs.msg.value)
                g_force = float(gs.msg.force)
                g_mode = str(gs.msg.mode)
                g_hz = float(gs.hz)
                foc = gs.msg.foc_status
                g_en = bool(foc.driver_enable_status)
                g_homed = bool(foc.homing_status)
                for flag in (
                    "voltage_too_low",
                    "motor_overheating",
                    "driver_overcurrent",
                    "driver_overheating",
                    "sensor_status",
                    "driver_error_status",
                ):
                    if getattr(foc, flag, False):
                        g_faults.append(flag)

            return RawTelemetry(
                timestamp=time.time(),
                connected=True,
                ready=self._ready,
                armed=armed,
                arm_status=arm_status_str,
                ctrl_mode=ctrl_mode_str,
                motion_status=motion_status_str,
                faults=faults,
                joints_rad=joints_rad,
                flange_pose=flange_pose,
                gripper_width_m=g_width,
                gripper_force_n=g_force,
                gripper_enabled=g_en,
                gripper_homed=g_homed,
                gripper_mode=g_mode,
                gripper_faults=g_faults,
                gripper_hz=g_hz,
                can_hz=can_hz,
            )

    def _ensure_mode(self, mode: str) -> None:
        if self._last_motion_mode != mode:
            self._robot.set_motion_mode(mode)
            self._last_motion_mode = mode
            time.sleep(0.05)

    def enable(self, timeout_s: float = 6.0) -> bool:
        with self._lock:
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline:
                self._robot.enable()
                st = self._robot.get_arm_status()
                if st and "JOINT_BRAKE_NOT_RELEASED" not in str(st.msg.arm_status):
                    time.sleep(0.2)
                    self._last_motion_mode = None
                    return True
                time.sleep(0.2)
            return False

    def disable(self, timeout_s: float = 4.0) -> bool:
        with self._lock:
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline:
                self._robot.disable()
                st = self._robot.get_arm_status()
                if st and "JOINT_BRAKE_NOT_RELEASED" in str(st.msg.arm_status):
                    self._last_motion_mode = None
                    return True
                time.sleep(0.2)
            return False

    def set_speed_percent(self, speed_pct: int) -> None:
        with self._lock:
            self._robot.set_speed_percent(int(speed_pct))

    def move_j(self, joints_rad: List[float]) -> None:
        with self._lock:
            self._ensure_mode("j")
            self._robot.move_j(list(joints_rad))

    def move_p(self, pose: List[float]) -> None:
        with self._lock:
            self._ensure_mode("p")
            self._robot.move_p(list(pose))

    def move_l(self, pose: List[float]) -> None:
        with self._lock:
            self._ensure_mode("l")
            self._robot.move_l(list(pose))

    def move_c(
        self, start_pose: List[float], mid_pose: List[float], end_pose: List[float]
    ) -> None:
        with self._lock:
            self._ensure_mode("c")
            self._robot.move_c(list(start_pose), list(mid_pose), list(end_pose))

    def move_js(self, joints_rad: List[float]) -> None:
        with self._lock:
            if self._last_motion_mode != "js":
                self._robot.set_motion_mode("js")
                self._last_motion_mode = "js"
            self._robot.move_js(list(joints_rad))

    def hold_current(self) -> None:
        with self._lock:
            j = self._robot.get_joint_angles()
            if j is not None:
                self._robot.set_speed_percent(10)
                self._robot.set_motion_mode("j")
                self._last_motion_mode = "j"
                self._robot.move_j(list(j.msg))

    def move_gripper(self, width_m: float, force_n: float = 1.0) -> None:
        with self._lock:
            self._effector.move_gripper_m(value=float(width_m), force=float(force_n))

    def disable_gripper(self) -> None:
        with self._lock:
            self._effector.disable_gripper()
