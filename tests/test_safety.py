"""Unit tests for L2 SafetyGate and 50 Hz StreamShaper."""

import math
import pytest

from nero_control.kinematics import fk_flange_pose
from nero_control.models import FloorMode, SafetyConfig
from nero_control.safety import SafetyGate, SafetyViolation, StreamShaper


def test_ready_pose_passes_normal_floor():
    cfg = SafetyConfig()
    gate = SafetyGate(cfg)
    q_ready = [math.radians(x) for x in cfg.ready_joints_deg]
    flange, tip = gate.check_joints_target(q_ready, FloorMode.NORMAL)
    assert flange[2] > 0.35
    assert gate.tip_clearance_m(tip) > 0.15


def test_park_pose_rejected_in_normal_and_pick_allowed_only_for_park():
    cfg = SafetyConfig()
    gate = SafetyGate(cfg)
    q_park = [math.radians(x) for x in cfg.park_joints_deg]
    with pytest.raises(SafetyViolation):
        gate.check_joints_target(q_park, FloorMode.NORMAL)
    with pytest.raises(SafetyViolation):
        gate.check_joints_target(q_park, FloorMode.PICK)
    # Explicitly allowed during slow-park descent
    gate.check_joints_target(q_park, FloorMode.PICK, allow_park_floor=True)


def test_three_tier_z_floor_vertical_gripper():
    cfg = SafetyConfig()
    gate = SafetyGate(cfg)
    # Use exact vertical-down orientation from rest_gripper
    q_park = [math.radians(x) for x in cfg.park_joints_deg]
    base_pose = fk_flange_pose(q_park)  # z_flange ~= 0.1600 -> clearance ~= 0 mm

    # +12 mm clearance: rejected in NORMAL (>=20mm), accepted in PICK (>=5mm)
    pose_12mm = list(base_pose)
    pose_12mm[2] += 0.012
    with pytest.raises(SafetyViolation):
        gate.check_workspace_and_floor(pose_12mm, FloorMode.NORMAL)
    gate.check_workspace_and_floor(pose_12mm, FloorMode.PICK)

    # +2 mm clearance: rejected even in PICK
    pose_2mm = list(base_pose)
    pose_2mm[2] += 0.002
    with pytest.raises(SafetyViolation):
        gate.check_workspace_and_floor(pose_2mm, FloorMode.PICK)

    # +30 mm clearance: accepted in NORMAL
    pose_30mm = list(base_pose)
    pose_30mm[2] += 0.030
    gate.check_workspace_and_floor(pose_30mm, FloorMode.NORMAL)


def test_sideways_wrist_housing_floor_enforced():
    cfg = SafetyConfig()
    gate = SafetyGate(cfg)
    # Horizontal wrist (rx=0, ry=0, rz=0 -> tip at z_flange - 0.0235):
    # Even if tip is above +5 mm, flange z=0.040 m must be rejected (< 0.045 m)
    pose_low_wrist = [-0.35, 0.0, 0.040, 0.0, 0.0, 0.0]
    with pytest.raises(SafetyViolation, match="wrist-clearance"):
        gate.check_workspace_and_floor(pose_low_wrist, FloorMode.PICK)


def test_joint_limits_and_speed_caps():
    cfg = SafetyConfig()
    gate = SafetyGate(cfg)
    bad_q = [math.radians(x) for x in [0, 25, 0, 75, 0, 15, 95.0]]  # J7 > 88 deg
    with pytest.raises(SafetyViolation, match="J7"):
        gate.check_joints_target(bad_q, FloorMode.NORMAL)

    assert gate.clamp_speed_pct(100, FloorMode.NORMAL) == cfg.max_speed_normal_pct
    assert gate.clamp_speed_pct(100, FloorMode.PICK) == cfg.max_speed_pick_pct


def test_stream_shaper_ramp_in_and_floor_barrier():
    cfg = SafetyConfig()
    gate = SafetyGate(cfg)
    shaper = StreamShaper(gate)

    q_ready = [math.radians(x) for x in cfg.ready_joints_deg]
    shaper.start(q_ready)

    # Command a huge jump on J1; first tick must be tiny due to C2 ramp-in + acc clamp
    q_far = list(q_ready)
    q_far[0] += math.radians(40.0)
    q1, warn = shaper.step(0.02, target_q_rad=q_far, floor_mode=FloorMode.NORMAL)
    assert warn is None
    assert abs(math.degrees(q1[0] - q_ready[0])) < 0.2

    # Now try to drive straight into the tabletop -> barrier must hold safe pose
    q_crash = [math.radians(x) for x in cfg.park_joints_deg]
    for _ in range(150):
        q_out, warn = shaper.step(0.02, target_q_rad=q_crash, floor_mode=FloorMode.NORMAL)
    _, tip = gate.check_joints_target(q_out, FloorMode.NORMAL)
    assert gate.tip_clearance_m(tip) >= cfg.z_tip_normal_min_m
