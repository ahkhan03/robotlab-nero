#!/usr/bin/env python3
"""Example 03: Guarded 50 Hz STREAM_JS smooth wave + dead-man watchdog demo.

Start the MuJoCo sim server first in another terminal:
    .venv/bin/python scripts/run_mujoco_sim.py --viewer

Then run:
    .venv/bin/python examples/03_stream_js_wave.py
"""

from __future__ import annotations

import argparse
import math
import time

from nero_control.client import NeroClient


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="http://127.0.0.1:8091", help="Daemon URL (default: MuJoCo sim)")
    ap.add_argument("--duration", type=float, default=4.0)
    args = ap.parse_args()

    with NeroClient(args.url, owner="example-stream-js", lease_ttl_s=20.0) as cli:
        cli.enable()
        st = cli.go_ready(speed_pct=20)
        base = list(st.joints_deg)

        print(f"Streaming 50 Hz cosine wave on J1/J6 for {args.duration:.1f}s...")
        with cli.open_stream() as stream:
            t0 = time.monotonic()
            ticks = 0
            while True:
                dt = time.monotonic() - t0
                if dt > args.duration:
                    break
                phase = 0.5 * (1.0 - math.cos(2.0 * math.pi * dt / args.duration))
                target = list(base)
                target[0] = base[0] + 15.0 * phase
                target[5] = base[5] - 10.0 * phase
                resp = stream.send(joints_deg=target)
                if not resp["ok"]:
                    raise RuntimeError(f"Stream rejected: {resp}")
                ticks += 1
                time.sleep(0.02)

        print(f"Sent {ticks} ticks. Pausing 0.7s to verify L2 dead-man watchdog auto-hold...")
        time.sleep(0.7)
        st = cli.state()
        print(f"Post-watchdog state: mode={st.mode.value} stream_active={st.stream_active}")

        print("Parking slowly & disarming...")
        cli.park(disarm=True)
        print("Done!")


if __name__ == "__main__":
    main()
