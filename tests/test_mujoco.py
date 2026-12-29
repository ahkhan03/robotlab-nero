"""Integration tests for MuJoCoNeroBackend: FK parity, DLS IK, physics, gripper, and rendering."""

import math
import time
import numpy as np
import pytest
from fastapi.testclient import TestClient

from nero_control.backend_mujoco import DEFAULT_SCENE_PATH, MuJoCoNeroBackend
from nero_control.kinematics import fk_flange_pose, rpy_to_rot
from nero_control.models import FloorMode, SafetyConfig
from nero_control.server import create_app

pytestmark = pytest.mark.skipif(
    not DEFAULT_SCENE_PATH.exists(),
    reason="MuJoCo NERO assets not fetched (run scripts/fetch_assets.sh)",
)


def test_mujoco_fk_matches_analytical_and_firmware():
    cfg = SafetyConfig()
    backend = MuJoCoNeroBackend(cfg, enable_renderer=False)
    backend.connect()
    try:
        t = backend.read_telemetry()
        fp_an = fk_flange_pose(t.joints_rad)
        pos_err_mm = np.linalg.norm(np.array(t.flange_pose[:3]) - np.array(fp_an[:3])) * 1000.0
        assert pos_err_mm < 0.2
        assert np.allclose(
            rpy_to_rot(*t.flange_pose[3:]), rpy_to_rot(*fp_an[3:]), atol=2e-3
        )
    finally:
        backend.disconnect()


def test_mujoco_full_api_ik_gripper_and_camera():
    cfg = SafetyConfig(stream_stale_timeout_s=0.15)
    backend = MuJoCoNeroBackend(cfg, enable_renderer=True, render_size=(640, 360))
    app = create_app(backend=backend, safety_cfg=cfg, camera_stream="bench1_cam")

    with TestClient(app) as client:
        # Config reports mujoco cameras
        c = client.get("/api/config").json()
        assert c["camera_backend"] == "mujoco"
        assert len(c["camera_streams"]) == 3

        # Offscreen render works for all 3 virtual cameras
        for cam in ("bench1_cam", "overhead_cam", "iso_cam"):
            r = client.get(f"/cam/frame.jpeg?src={cam}")
            assert r.status_code == 200
            assert r.headers["content-type"] == "image/jpeg"
            assert r.content[:2] == b"\xff\xd8" and len(r.content) > 5000

        # Acquire lease, enable, lift to ready
        tok = client.post("/api/lease/acquire", json={"owner": "mj-test", "ttl_s": 20.0}).json()["token"]
        st = client.post("/api/enable", json={"token": tok}).json()
        assert st["armed"] is True

        st = client.post("/api/ready", json={"token": tok, "speed_pct": 40, "wait": True}).json()
        assert st["tip_z_clearance_m"] > 0.25
        assert st["faults"] == []

        # Straight-line move_l via DLS Jacobian IK (+6 cm Y)
        p0 = list(st["flange_pose"])
        p1 = list(p0)
        p1[1] += 0.06
        st = client.post(
            "/api/move_l",
            json={"token": tok, "pose": p1, "speed_pct": 40, "floor_mode": "normal", "wait": True},
        ).json()
        assert abs(st["flange_pose"][1] - p1[1]) < 0.008

        # Circular arc move_c via DLS Jacobian IK
        p_mid = list(p1)
        p_mid[1] -= 0.03
        p_mid[2] += 0.03
        st = client.post(
            "/api/move_c",
            json={
                "token": tok,
                "mid_pose": p_mid,
                "end_pose": p0,
                "speed_pct": 40,
                "floor_mode": "normal",
                "wait": True,
            },
        ).json()
        assert abs(st["flange_pose"][1] - p0[1]) < 0.01

        # Gripper open to 80 mm in MuJoCo physics
        st = client.post(
            "/api/gripper", json={"token": tok, "width_m": 0.08, "force_n": 1.0, "wait_s": 0.4}
        ).json()
        assert 0.072 <= st["gripper"]["width_m"] <= 0.085

        # Slow park & disarm cleanly
        st = client.post("/api/park", json={"token": tok, "disarm": True}).json()
        assert st["armed"] is False
        assert st["mode"] == "disarmed"
