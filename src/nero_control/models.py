"""Pydantic schemas and domain types for nero_control L1+L2."""

from __future__ import annotations

from enum import Enum
from typing import List, Optional, Tuple
from pydantic import BaseModel, Field


class ControlMode(str, Enum):
    DISARMED = "disarmed"
    IDLE = "idle"
    MOVING_PTP = "moving_ptp"
    STREAM_JS = "stream_js"
    PARKING = "parking"
    ESTOPPED = "estopped"
    FAULT = "fault"


class FloorMode(str, Enum):
    NORMAL = "normal"   # z_tip >= 0.020 m (default safe operation)
    PICK = "pick"       # z_tip >= 0.005 m (+5 mm hard physical floor, speed-capped)


class SafetyConfig(BaseModel):
    # Panel soft limits (deg), with safety margin applied inside L2
    joint_min_deg: List[float] = Field(
        default_factory=lambda: [-152.0, -97.0, -155.0, -55.0, -155.0, -40.0, -88.0]
    )
    joint_max_deg: List[float] = Field(
        default_factory=lambda: [152.0, 97.0, 155.0, 120.0, 155.0, 53.0, 88.0]
    )

    # Gripper tip offset in NERO firmware flange frame (m), verified against
    # open_nero URDF + live get_flange_pose() (0.008 mm match):
    # URDF link7 -> gripper_joint1 is [+0.1733, 0, -0.0235], and R_fw = R_link7 @ diag(-1,-1,+1)
    tip_offset_in_flange_m: Tuple[float, float, float] = (-0.1733, 0.0, -0.0235)
    # Tabletop height in NERO base frame (m), calibrated from physical gripper-tip contact
    z_table_m: float = -0.0094

    # 3-tier Z floor (clearances above z_table_m, m)
    z_tip_normal_min_m: float = 0.020    # +20 mm above tabletop (default normal operation)
    z_tip_pick_min_m: float = 0.005      # +5 mm hard physical floor (explicit slow-pick mode)
    z_flange_min_m: float = 0.045        # wrist/flange clearance above z=0 if tilted sideways
    z_max_m: float = 0.78

    # Bench 1 XY workspace envelope (m, base frame; NERO faces -X over Bench 1)
    x_min_m: float = -0.72
    x_max_m: float = 0.35
    y_min_m: float = -0.55
    y_max_m: float = 0.55

    # Speed caps (%)
    max_speed_normal_pct: int = 40
    max_speed_pick_pct: int = 15
    ready_speed_pct: int = 15
    pre_park_speed_pct: int = 15
    park_descent_speed_pct: int = 5

    # STREAM_JS (50 Hz) shaping & rate clamps
    stream_hz: float = 50.0
    stream_max_vel_deg_s: float = 35.0
    stream_max_acc_deg_s2: float = 120.0
    stream_ramp_in_s: float = 0.40
    stream_stale_timeout_s: float = 0.25

    # Gripper limits
    gripper_min_m: float = 0.0
    gripper_max_m: float = 0.10
    gripper_max_force_n: float = 3.0

    # Key poses (deg)
    ready_joints_deg: List[float] = Field(
        default_factory=lambda: [0.0, 25.0, 0.0, 75.0, 0.0, 15.0, 0.0]
    )
    park_joints_deg: List[float] = Field(
        default_factory=lambda: [4.08, 40.82, -3.27, 102.09, 5.12, -6.47, 22.98]
    )
    pre_park_delta_deg: List[float] = Field(
        default_factory=lambda: [0.0, -6.0, 0.0, -8.0, 0.0, 0.0, 0.0]
    )


class LeaseInfo(BaseModel):
    owner: str
    token: str
    acquired_at: float
    expires_at: float
    ttl_s: float


class PublicLeaseInfo(BaseModel):
    owner: str
    acquired_at: float
    expires_at: float
    ttl_s: float
    remaining_s: float


class GripperState(BaseModel):
    width_m: float = 0.0
    force_n: float = 0.0
    enabled: bool = False
    homed: bool = False
    mode: str = "width"
    faults: List[str] = Field(default_factory=list)
    hz: float = 0.0


class RobotState(BaseModel):
    timestamp: float
    backend: str
    connected: bool
    ready: bool
    armed: bool
    mode: ControlMode
    floor_mode: FloorMode
    arm_status: str
    ctrl_mode: str
    motion_status: str
    faults: List[str] = Field(default_factory=list)
    joints_rad: List[float]
    joints_deg: List[float]
    flange_pose: List[float]  # [x, y, z, rx, ry, rz] (m, rad)
    tip_xyz: List[float]      # [x, y, z] (m)
    tip_z_clearance_m: float  # z_tip - z_tip_pick_min_m
    gripper: GripperState
    lease: Optional[PublicLeaseInfo] = None
    last_error: Optional[str] = None
    stream_active: bool = False
    stream_hz_actual: float = 0.0
    can_hz: float = 0.0


# --- Request models ---

class LeaseAcquireReq(BaseModel):
    owner: str = Field(..., min_length=1, max_length=64)
    ttl_s: float = Field(default=15.0, ge=2.0, le=300.0)
    force: bool = False


class LeaseTokenReq(BaseModel):
    token: str


class EnableReq(BaseModel):
    token: str


class FloorModeReq(BaseModel):
    token: str
    floor_mode: FloorMode


class MoveJReq(BaseModel):
    token: str
    joints_deg: Optional[List[float]] = None
    joints_rad: Optional[List[float]] = None
    speed_pct: int = Field(default=20, ge=1, le=100)
    floor_mode: FloorMode = FloorMode.NORMAL
    wait: bool = True
    timeout_s: float = Field(default=15.0, ge=0.5, le=60.0)


class MovePoseReq(BaseModel):
    token: str
    pose: List[float] = Field(..., min_length=6, max_length=6)  # flange [x,y,z,rx,ry,rz]
    speed_pct: int = Field(default=20, ge=1, le=100)
    floor_mode: FloorMode = FloorMode.NORMAL
    wait: bool = True
    timeout_s: float = Field(default=15.0, ge=0.5, le=60.0)


class MoveCReq(BaseModel):
    token: str
    mid_pose: List[float] = Field(..., min_length=6, max_length=6)
    end_pose: List[float] = Field(..., min_length=6, max_length=6)
    speed_pct: int = Field(default=20, ge=1, le=100)
    floor_mode: FloorMode = FloorMode.NORMAL
    wait: bool = True
    timeout_s: float = Field(default=15.0, ge=0.5, le=60.0)


class GripperReq(BaseModel):
    token: str
    width_m: float = Field(..., ge=0.0, le=0.10)
    force_n: float = Field(default=1.0, ge=0.1, le=3.0)
    wait_s: float = Field(default=0.0, ge=0.0, le=5.0)


class ReadyReq(BaseModel):
    token: str
    speed_pct: Optional[int] = Field(default=None, ge=1, le=40)
    wait: bool = True


class ParkReq(BaseModel):
    token: Optional[str] = None  # park is allowed even without lease (preemptive safe action)
    disarm: bool = True


class StreamTargetMsg(BaseModel):
    token: str
    joints_deg: Optional[List[float]] = None
    joints_rad: Optional[List[float]] = None
    dq_deg_s: Optional[List[float]] = None
    gripper_width_m: Optional[float] = None
    gripper_force_n: float = 1.0
    floor_mode: FloorMode = FloorMode.NORMAL
