"""Verify NERO 7-DOF FK & tip geometry against live hardware measurements."""

import math
import numpy as np

from nero_control.kinematics import (
    DEFAULT_GRIPPER_TIP_OFFSET_FW,
    fk_flange_pose,
    fk_tip_xyz,
    flange_pose_to_tip_xyz,
    rpy_to_rot,
)
from nero_control.models import SafetyConfig


def test_fk_matches_live_nero_rest_bare():
    q = [
        0.048415433450322704,
        1.2551535315717222,
        0.19278906917529362,
        1.1925311180101654,
        -0.36592573097313114,
        0.1318945315732115,
        1.6973326975644856,
    ]
    meas = [-0.456199, -0.092761, 0.027439, -1.7585064878468866, -0.5917538828886775, -2.7369031599298683]
    fp = fk_flange_pose(q)
    pos_err_mm = np.linalg.norm(np.array(fp[:3]) - np.array(meas[:3])) * 1000.0
    assert pos_err_mm < 0.05
    R_fk = rpy_to_rot(*fp[3:])
    R_meas = rpy_to_rot(*meas[3:])
    assert np.allclose(R_fk, R_meas, atol=2e-4)


def test_fk_matches_live_nero_rest_gripper_and_table_contact():
    q = [0.07126, 0.71241, -0.05704, 1.78186, 0.08931, -0.11285, 0.40111]
    meas = [-0.364684, -0.034343, 0.160, 1.1656705008219728, -1.297687205442824, 0.41701151817900506]
    fp, tip = fk_tip_xyz(q, DEFAULT_GRIPPER_TIP_OFFSET_FW)
    pos_err_mm = np.linalg.norm(np.array(fp[:3]) - np.array(meas[:3])) * 1000.0
    assert pos_err_mm < 0.05
    R_fk = rpy_to_rot(*fp[3:])
    R_meas = rpy_to_rot(*meas[3:])
    assert np.allclose(R_fk, R_meas, atol=2e-4)

    # Tip computed from firmware flange pose matches fk_tip_xyz identically
    tip_from_fp = flange_pose_to_tip_xyz(meas, DEFAULT_GRIPPER_TIP_OFFSET_FW)
    assert np.allclose(tip, tip_from_fp, atol=1e-4)

    # Tabletop contact clearance is within 1 mm of zero
    cfg = SafetyConfig()
    clearance_mm = (tip[2] - cfg.z_table_m) * 1000.0
    assert abs(clearance_mm) < 1.0
