"""Abstract L1 backend interface shared by real CAN hardware and simulators."""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import List, Optional


@dataclass
class RawTelemetry:
    timestamp: float
    connected: bool
    ready: bool
    armed: bool
    arm_status: str
    ctrl_mode: str
    motion_status: str
    faults: List[str] = field(default_factory=list)
    joints_rad: List[float] = field(default_factory=lambda: [0.0] * 7)
    flange_pose: List[float] = field(default_factory=lambda: [0.0] * 6)
    gripper_width_m: float = 0.0
    gripper_force_n: float = 0.0
    gripper_enabled: bool = False
    gripper_homed: bool = False
    gripper_mode: str = "width"
    gripper_faults: List[str] = field(default_factory=list)
    gripper_hz: float = 0.0
    can_hz: float = 0.0


class NeroBackend(ABC):
    name: str = "abstract"

    @abstractmethod
    def connect(self) -> None:
        """Open hardware/sim connection and wait until all telemetry frames are live."""

    @abstractmethod
    def disconnect(self) -> None:
        """Cleanly release hardware/sim resources (MUST NOT wedge USB-CAN)."""

    @abstractmethod
    def read_telemetry(self) -> RawTelemetry:
        """Return latest non-blocking telemetry snapshot."""

    @abstractmethod
    def enable(self, timeout_s: float = 6.0) -> bool:
        """Enable arm and wait for joint brakes to release."""

    @abstractmethod
    def disable(self, timeout_s: float = 4.0) -> bool:
        """Disarm arm and engage joint brakes."""

    @abstractmethod
    def set_speed_percent(self, speed_pct: int) -> None:
        """Set firmware PTP/Cartesian speed percent."""

    @abstractmethod
    def move_j(self, joints_rad: List[float]) -> None:
        """Send firmware joint-space PTP move."""

    @abstractmethod
    def move_p(self, pose: List[float]) -> None:
        """Send firmware Cartesian PTP move."""

    @abstractmethod
    def move_l(self, pose: List[float]) -> None:
        """Send firmware linear Cartesian move."""

    @abstractmethod
    def move_c(self, start_pose: List[float], mid_pose: List[float], end_pose: List[float]) -> None:
        """Send firmware circular arc move (<180 deg, live start_pose)."""

    @abstractmethod
    def move_js(self, joints_rad: List[float]) -> None:
        """Send single instantaneous joint-space streaming tick (50-100 Hz)."""

    @abstractmethod
    def hold_current(self) -> None:
        """Immediately hold the current joint position (safe halt without dropping brakes)."""

    @abstractmethod
    def move_gripper(self, width_m: float, force_n: float = 1.0) -> None:
        """Command gripper width (m) and force (N)."""

    @abstractmethod
    def disable_gripper(self) -> None:
        """Disable gripper motor."""
