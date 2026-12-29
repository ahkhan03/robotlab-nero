#!/usr/bin/env python3
"""Example 01: Read-only telemetry check (no motion lease required).

Start the MuJoCo sim server first in another terminal:
    .venv/bin/python scripts/run_mujoco_sim.py --viewer

Then run this script:
    .venv/bin/python examples/01_read_state.py
    .venv/bin/python examples/01_read_state.py --url http://192.168.50.102:8090
"""

from __future__ import annotations

import argparse
from nero_control.client import NeroClient


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="http://127.0.0.1:8091", help="Daemon URL (sim :8091 or real :8090)")
    args = ap.parse_args()

    cli = NeroClient(args.url, owner="example-ro")
    try:
        st = cli.state()
        print(f"Backend:        {st.backend} ({st.can_hz:.0f} Hz)")
        print(f"Mode / Armed:   {st.mode.value} / armed={st.armed} ({st.arm_status})")
        print(f"Joints (deg):   {[round(x, 2) for x in st.joints_deg]}")
        print(f"Flange XYZ (m): {[round(x, 4) for x in st.flange_pose[:3]]}")
        print(f"Tip XYZ (m):    {[round(x, 4) for x in st.tip_xyz]}")
        print(f"Tip Clearance:  {st.tip_z_clearance_m * 1000:.1f} mm above tabletop")
        print(f"Gripper:        {st.gripper.width_m * 1000:.1f} mm @ {st.gripper.force_n:.2f} N")
        print(f"Active Lease:   {st.lease.owner if st.lease else 'Free'}")
    finally:
        cli._http.close()


if __name__ == "__main__":
    main()
