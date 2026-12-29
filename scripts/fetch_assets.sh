#!/usr/bin/env bash
# Fetch official AgileX NERO MuJoCo MJCF & meshes (~24 MB) from agx_arm_sim.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
DEST="$ROOT/assets/mujoco_nero"
BASE_URL="https://raw.githubusercontent.com/agilexrobotics/agx_arm_sim/master/mujoco/agilex_arm/agilex_nero"

mkdir -p "$DEST/assets"

FILES=(
  "nero.xml"
  "assets/base_link.obj"
  "assets/link1.obj"
  "assets/link2.obj"
  "assets/link3.obj"
  "assets/link4.obj"
  "assets/link5.obj"
  "assets/link6.obj"
  "assets/link7.obj"
  "assets/gripper_flange.stl"
  "assets/gripper_base.stl"
  "assets/gripper_link1.stl"
  "assets/gripper_link2.stl"
)

for f in "${FILES[@]}"; do
  if [ ! -s "$DEST/$f" ]; then
    echo "Downloading $f ..."
    curl -fSL --retry 5 --retry-delay 2 --retry-all-errors "$BASE_URL/$f" -o "$DEST/$f.tmp"
    mv "$DEST/$f.tmp" "$DEST/$f"
  fi
done

echo "All MuJoCo NERO assets ready in $DEST"
du -sh "$DEST"
