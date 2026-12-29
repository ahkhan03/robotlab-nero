"""Live end-to-end LAN verification of pi-nero L1+L2 daemon via NeroClient."""

from __future__ import annotations

import math
import time

from nero_control.client import NeroClient
from nero_control.models import FloorMode, SafetyConfig

BASE_URL = "http://192.168.50.102:8090"


def main() -> None:
    cfg = SafetyConfig()

    # 1. Read-only telemetry check (no lease)
    ro = NeroClient(BASE_URL, owner="verify-ro")
    st0 = ro.state()
    print(
        f"[1] Read-only state: backend={st0.backend} ready={st0.ready} armed={st0.armed} "
        f"can_hz={st0.can_hz} z_flange={st0.flange_pose[2]:.4f}m "
        f"tip_clear={st0.tip_z_clearance_m*1000:.1f}mm"
    )
    assert st0.connected and st0.ready, "Daemon not ready!"

    # Verify mutating call without lease is rejected
    try:
        ro._post("/api/enable", {"token": "invalid-token"})
        raise AssertionError("Expected 403 without valid lease!")
    except RuntimeError as exc:
        assert "403" in str(exc)
        print(f"[2] No-lease rejection OK: {exc}")
    ro._http.close()

    # 2. Full leased hardware verification
    with NeroClient(BASE_URL, owner="verify-e2e", lease_ttl_s=20.0) as cli:
        # Safety gate rejections BEFORE arming/moving
        try:
            cli.move_j(joints_deg=cfg.park_joints_deg, speed_pct=20, floor_mode=FloorMode.NORMAL)
            raise AssertionError("Expected 422 for normal-mode tabletop pose!")
        except RuntimeError as exc:
            assert "422" in str(exc)
            print(f"[3] Normal Z-floor rejection OK: {exc}")

        # Enable + Go Ready
        st = cli.enable()
        assert st.armed, "Arm failed to enable!"
        print(f"[4] Enabled: status={st.arm_status} mode={st.mode}")

        st = cli.go_ready(speed_pct=15, wait=True)
        print(
            f"[5] Ready pose: z_flange={st.flange_pose[2]:.4f}m "
            f"tip_clear={st.tip_z_clearance_m*1000:.1f}mm"
        )
        assert st.tip_z_clearance_m > 0.15

        # Guarded move_l: +5 cm Y and back
        p_ready = list(st.flange_pose)
        p_shift = list(p_ready)
        p_shift[1] += 0.05
        st = cli.move_l(p_shift, speed_pct=20, wait=True)
        print(f"[6a] move_l +5cm Y: flange_y={st.flange_pose[1]:.4f}m (target {p_shift[1]:.4f}m)")
        st = cli.move_l(p_ready, speed_pct=20, wait=True)
        print(f"[6b] move_l return: flange_y={st.flange_pose[1]:.4f}m")

        # Gripper open -> close
        st = cli.gripper(0.06, force_n=1.0, wait_s=1.8)
        print(f"[7a] Gripper 60mm -> measured {st.gripper.width_m*1000:.2f} mm")
        assert 55.0 <= st.gripper.width_m * 1000 <= 65.0
        st = cli.gripper(0.0, force_n=1.0, wait_s=1.8)
        print(f"[7b] Gripper 0mm  -> measured {st.gripper.width_m*1000:.2f} mm")

        # Mode C: Guarded 50 Hz STREAM_JS gentle +/-6 deg wave on J1 + watchdog auto-hold test
        base_deg = list(st.joints_deg)
        print("[8a] Starting 50 Hz STREAM_JS (+/-6 deg J1 cosine wave, 2.5s)...")
        with cli.open_stream() as stream:
            t0 = time.monotonic()
            ticks = 0
            while True:
                dt = time.monotonic() - t0
                if dt > 2.5:
                    break
                # Smooth cosine wave starting and ending at 0
                delta = 6.0 * 0.5 * (1.0 - math.cos(2.0 * math.pi * dt / 2.5))
                tgt = list(base_deg)
                tgt[0] = base_deg[0] + delta
                resp = stream.send(joints_deg=tgt)
                assert resp["ok"], f"Stream rejected: {resp}"
                ticks += 1
                time.sleep(0.02)
            print(f"[8b] Streamed {ticks} packets; stopping packets to test dead-man watchdog...")

        time.sleep(0.75)
        st = cli.state()
        print(f"[8c] Post-watchdog state: mode={st.mode} stream_active={st.stream_active}")
        assert st.stream_active is False and st.mode.value == "idle"

        # Two-stage slow park & disarm
        print("[9] Running two-stage slow park & disarm...")
        st = cli.park(disarm=True)
        print(
            f"[10] Parked & disarmed: armed={st.armed} mode={st.mode} "
            f"z_flange={st.flange_pose[2]:.4f}m tip_clear={st.tip_z_clearance_m*1000:.1f}mm"
        )
        assert not st.armed and st.mode.value == "disarmed"

    print("\nALL LIVE L1+L2 BENCH 1 CHECKS PASSED!")


if __name__ == "__main__":
    main()
