"""End-to-end REST & WebSocket integration tests against SimNeroBackend."""

import time
from fastapi.testclient import TestClient

from nero_control.backend_sim import SimNeroBackend
from nero_control.models import SafetyConfig
from nero_control.server import create_app


def make_client() -> TestClient:
    cfg = SafetyConfig(stream_stale_timeout_s=0.15)
    app = create_app(backend=SimNeroBackend(cfg), safety_cfg=cfg)
    return TestClient(app)


def test_full_lifecycle_safety_lease_and_stream():
    with make_client() as client:
        # 1. Read-only endpoints work without a lease
        r = client.get("/api/health")
        assert r.status_code == 200
        assert r.json()["ok"] is True

        r = client.get("/")
        assert r.status_code == 200
        assert "AgileX NERO" in r.text

        # 2. Mutating command rejected without lease
        r = client.post("/api/enable", json={"token": "bogus"})
        assert r.status_code == 403

        # 3. Acquire lease, verify second client blocked unless force=True
        lease = client.post("/api/lease/acquire", json={"owner": "tester1", "ttl_s": 10.0}).json()
        tok = lease["token"]

        r = client.post("/api/lease/acquire", json={"owner": "tester2", "ttl_s": 10.0})
        assert r.status_code == 403

        # 4. Enable -> Go Ready -> Gripper
        st = client.post("/api/enable", json={"token": tok}).json()
        assert st["armed"] is True

        st = client.post("/api/ready", json={"token": tok, "wait": True}).json()
        assert st["tip_z_clearance_m"] > 0.15

        st = client.post(
            "/api/gripper", json={"token": tok, "width_m": 0.06, "force_n": 1.0}
        ).json()
        assert abs(st["gripper"]["width_m"] - 0.06) < 1e-4

        # 5. Safety rejection: driving down to park pose via normal move_j must fail 422
        park_deg = SafetyConfig().park_joints_deg
        r = client.post(
            "/api/move_j",
            json={"token": tok, "joints_deg": park_deg, "speed_pct": 20, "floor_mode": "normal"},
        )
        assert r.status_code == 422

        # 6. Guarded STREAM_JS via WebSocket + watchdog stale auto-stop
        with client.websocket_connect("/ws/stream") as ws:
            target = [5.0, 25.0, 0.0, 75.0, 0.0, 15.0, 0.0]
            ws.send_json({"token": tok, "joints_deg": target})
            resp = ws.receive_json()
            assert resp["ok"] is True
            assert resp["state"]["stream_active"] is True

        # Stop sending -> watchdog smoothly stops STREAM_JS within ~0.5s
        time.sleep(0.55)
        st = client.get("/api/state").json()
        assert st["stream_active"] is False
        assert st["mode"] == "idle"

        # 7. Preemptive E-STOP works without lease & blocks motion until cleared
        st = client.post("/api/estop").json()
        assert st["mode"] == "estopped"
        assert st["lease"] is None

        lease2 = client.post("/api/lease/acquire", json={"owner": "tester1", "ttl_s": 10.0}).json()
        tok2 = lease2["token"]
        r = client.post("/api/ready", json={"token": tok2})
        assert r.status_code == 409

        st = client.post("/api/clear_estop", json={"token": tok2}).json()
        assert st["mode"] == "idle"

        # 8. Two-stage slow park closes gripper and disarms cleanly
        st = client.post("/api/park", json={"token": tok2, "disarm": True}).json()
        assert st["armed"] is False
        assert st["mode"] == "disarmed"
        assert st["gripper"]["width_m"] < 0.005
