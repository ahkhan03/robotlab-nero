#!/usr/bin/env python3
"""Cross-platform downloader for official AgileX NERO MuJoCo MJCF & meshes (~24 MB)."""

from __future__ import annotations

import sys
import time
import urllib.request
from pathlib import Path

BASE_URL = "https://raw.githubusercontent.com/agilexrobotics/agx_arm_sim/master/mujoco/agilex_arm/agilex_nero"
FILES = [
    "nero.xml",
    "assets/base_link.obj",
    "assets/link1.obj",
    "assets/link2.obj",
    "assets/link3.obj",
    "assets/link4.obj",
    "assets/link5.obj",
    "assets/link6.obj",
    "assets/link7.obj",
    "assets/gripper_flange.stl",
    "assets/gripper_base.stl",
    "assets/gripper_link1.stl",
    "assets/gripper_link2.stl",
]


def download_file(url: str, dest: Path, retries: int = 5) -> None:
    tmp = dest.with_suffix(dest.suffix + ".tmp")
    for attempt in range(1, retries + 1):
        try:
            urllib.request.urlretrieve(url, tmp)
            tmp.replace(dest)
            return
        except Exception as exc:
            if tmp.exists():
                tmp.unlink()
            if attempt == retries:
                raise RuntimeError(f"Failed downloading {url}: {exc}") from exc
            print(f"  retry {attempt}/{retries} after error: {exc}", flush=True)
            time.sleep(2.0)


def main() -> None:
    root = Path(__file__).resolve().parents[1]
    dest_root = root / "assets" / "mujoco_nero"
    (dest_root / "assets").mkdir(parents=True, exist_ok=True)

    for rel in FILES:
        dest = dest_root / rel
        if dest.exists() and dest.stat().st_size > 0:
            continue
        print(f"Downloading {rel} ...", flush=True)
        download_file(f"{BASE_URL}/{rel}", dest)

    total_mb = sum((dest_root / rel).stat().st_size for rel in FILES) / (1024 * 1024)
    print(f"All MuJoCo NERO assets ready in {dest_root} ({total_mb:.1f} MB)")


if __name__ == "__main__":
    try:
        main()
    except Exception as err:
        print(f"ERROR: {err}", file=sys.stderr)
        sys.exit(1)
