#!/usr/bin/env python3
"""Example 02: Safe pick-and-place of the red cube in Bench 1 MuJoCo sim.

Start the MuJoCo sim server first in another terminal:
    .venv/bin/python scripts/run_mujoco_sim.py --viewer

Then run:
    .venv/bin/python examples/02_pick_and_place.py
"""

from __future__ import annotations

import argparse
import math
import time

from nero_control.client import NeroClient
from nero_control.models import FloorMode

# Vertical-down firmware flange orientation (gripper -X points straight down [0, 0, -1])
# With this orientation, tip_xyz = flange_xyz + [+0.0235, 0.0, -0.1733]
RPY_DOWN = [0.0, -math.pi / 2.0, 0.0]


def flange_for_tip(tip_x: float, tip_y: float, tip_z: float) -> list[float]:
    """Convert desired gripper-tip XYZ (pointing straight down) to firmware flange pose."""
    return [tip_x - 0.0235, tip_y, tip_z + 0.1733, *RPY_DOWN]


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="http://127.0.0.1:8091", help="Daemon URL (default: MuJoCo sim)")
    args = ap.parse_args()

    pick_xy = (-0.38, 0.14)    # prop_cube_red initial position in bench1_nero.xml
    place_xy = (-0.38, -0.02)  # open drop-off spot on the bench

    with NeroClient(args.url, owner="example-pick-place", lease_ttl_s=30.0) as cli:
        print("1. Enabling arm & lifting to ready pose...")
        cli.enable()
        cli.go_ready(speed_pct=25)

        print("2. Opening gripper (85 mm) & moving above red cube...")
        cli.gripper(0.085, force_n=1.0, wait_s=0.4)
        cli.move_p(flange_for_tip(*pick_xy, 0.12), speed_pct=25)

        print("3. Slow linear descent onto cube (PICK floor mode)...")
        cli.move_l(flange_for_tip(*pick_xy, 0.010), speed_pct=12, floor_mode=FloorMode.PICK)

        print("4. Closing gripper gently to grasp cube...")
        cli.gripper(0.032, force_n=1.5, wait_s=0.6)

        print("5. Lifting cube cleanly off tabletop...")
        cli.move_l(flange_for_tip(*pick_xy, 0.14), speed_pct=20)

        print("6. Moving across bench to drop-off zone...")
        cli.move_l(flange_for_tip(*place_xy, 0.14), speed_pct=25)

        print("7. Lowering cube gently to tabletop...")
        cli.move_l(flange_for_tip(*place_xy, 0.014), speed_pct=12, floor_mode=FloorMode.PICK)

        print("8. Releasing cube & retracting...")
        cli.gripper(0.085, force_n=1.0, wait_s=0.5)
        cli.move_l(flange_for_tip(*place_xy, 0.14), speed_pct=20)

        print("9. Running two-stage slow park & disarm...")
        st = cli.park(disarm=True)
        print(f"Done! mode={st.mode.value} armed={st.armed}")


if __name__ == "__main__":
    main()
