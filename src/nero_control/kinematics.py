"""Verified 7-DOF AgileX NERO forward kinematics & tool-tip geometry.

Kinematic chain extracted from AgileX official `open_nero` / `agx_arm_sim`
(`agx_arm_description/urdf/nero_gripper_d435.urdf`) and cross-checked against
live NERO fw v1.21 `get_flange_pose()` telemetry (<= 0.015 mm position error,
<= 1e-4 rad orientation error).

Convention:
- Firmware `get_flange_pose()` returns `[x, y, z, rx, ry, rz]` (meters, radians)
  at the `link7` origin, with rotation `R_fw = Rz(rz) @ Ry(ry) @ Rx(rx)`
  (extrinsic XYZ / intrinsic ZYX Euler).
- `R_fw == R_urdf_link7 @ diag(-1, -1, +1)` (180 deg rotation about local Z).
- Therefore the URDF gripper tip offset `[+0.1733, 0.0, -0.0235]` in `link7`
  maps to `[-0.1733, 0.0, -0.0235]` in the firmware flange frame.
"""

from __future__ import annotations

import math
from typing import Iterable, List, Tuple

import numpy as np

# (xyz_m, rpy_rad) for revolute joints 1..7 (all rotate about local +Z)
_NERO_JOINTS: Tuple[Tuple[Tuple[float, float, float], Tuple[float, float, float]], ...] = (
    ((0.0, 0.0, 0.138), (0.0, 0.0, 0.0)),
    ((0.0, 0.0, 0.0), (1.5707963, 3.1415926, 0.0)),
    ((0.0, -0.31, 0.0), (-1.5707963, 0.0, 3.1415926926)),
    ((0.0, 0.0, 0.0), (-1.5707963, 0.0, 3.1415926926)),
    ((0.0, -0.27001, 0.0), (1.5707963, -1.5707963, 0.0)),
    ((0.0, 0.0, 0.0), (1.5707963, -1.5707963, 0.0)),
    ((0.0, -0.0235, 0.0), (1.5707963, 0.0, 0.0)),
)

_R_URDF_TO_FW = np.diag([-1.0, -1.0, 1.0])

DEFAULT_GRIPPER_TIP_OFFSET_FW = (-0.1733, 0.0, -0.0235)


def rpy_to_rot(rx: float, ry: float, rz: float) -> np.ndarray:
    """Extrinsic XYZ (intrinsic ZYX) Euler angles -> 3x3 rotation matrix."""
    cr, sr = math.cos(rx), math.sin(rx)
    cp, sp = math.cos(ry), math.sin(ry)
    cy, sy = math.cos(rz), math.sin(rz)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=float,
    )


def rot_to_rpy(R: np.ndarray) -> Tuple[float, float, float]:
    """3x3 rotation matrix -> extrinsic XYZ (rx, ry, rz) radians."""
    sy = max(-1.0, min(1.0, float(-R[2, 0])))
    ry = math.asin(sy)
    if abs(math.cos(ry)) > 1e-6:
        rx = math.atan2(float(R[2, 1]), float(R[2, 2]))
        rz = math.atan2(float(R[1, 0]), float(R[0, 0]))
    else:
        rx = math.atan2(float(-R[1, 2]), float(R[1, 1]))
        rz = 0.0
    return (rx, ry, rz)


# Precompute fixed joint-origin rotations for fast 50-200 Hz FK
_JOINT_FIXED_T: List[Tuple[np.ndarray, np.ndarray]] = [
    (rpy_to_rot(*rpy), np.array(xyz, dtype=float)) for xyz, rpy in _NERO_JOINTS
]


def fk_flange_matrix(joints_rad: Iterable[float]) -> np.ndarray:
    """Return 4x4 transform of NERO firmware flange frame in base frame."""
    q = list(joints_rad)
    if len(q) != 7:
        raise ValueError(f"Expected 7 joint angles, got {len(q)}")
    R = np.eye(3, dtype=float)
    p = np.zeros(3, dtype=float)
    for (R_fix, t_fix), qi in zip(_JOINT_FIXED_T, q):
        c, s = math.cos(qi), math.sin(qi)
        Rz_q = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=float)
        p = p + R @ t_fix
        R = R @ R_fix @ Rz_q
    T = np.eye(4, dtype=float)
    T[:3, :3] = R @ _R_URDF_TO_FW
    T[:3, 3] = p
    return T


def fk_flange_pose(joints_rad: Iterable[float]) -> List[float]:
    """Return firmware-equivalent flange pose `[x, y, z, rx, ry, rz]` (m, rad)."""
    T = fk_flange_matrix(joints_rad)
    rx, ry, rz = rot_to_rpy(T[:3, :3])
    return [float(T[0, 3]), float(T[1, 3]), float(T[2, 3]), rx, ry, rz]


def flange_pose_to_tip_xyz(
    flange_pose: Iterable[float],
    tip_offset_in_flange_m: Tuple[float, float, float] = DEFAULT_GRIPPER_TIP_OFFSET_FW,
) -> List[float]:
    """Compute world `[x, y, z]` of the gripper tip from firmware flange pose."""
    fp = list(flange_pose)
    if len(fp) != 6:
        raise ValueError(f"Expected 6-element flange pose, got {len(fp)}")
    R = rpy_to_rot(fp[3], fp[4], fp[5])
    offset = np.array(tip_offset_in_flange_m, dtype=float)
    tip = np.array(fp[:3], dtype=float) + R @ offset
    return [float(tip[0]), float(tip[1]), float(tip[2])]


def fk_tip_xyz(
    joints_rad: Iterable[float],
    tip_offset_in_flange_m: Tuple[float, float, float] = DEFAULT_GRIPPER_TIP_OFFSET_FW,
) -> Tuple[List[float], List[float]]:
    """Return `(flange_pose[6], tip_xyz[3])` from 7 joint angles in radians."""
    T = fk_flange_matrix(joints_rad)
    rx, ry, rz = rot_to_rpy(T[:3, :3])
    flange = [float(T[0, 3]), float(T[1, 3]), float(T[2, 3]), rx, ry, rz]
    tip = T[:3, 3] + T[:3, :3] @ np.array(tip_offset_in_flange_m, dtype=float)
    return flange, [float(tip[0]), float(tip[1]), float(tip[2])]
