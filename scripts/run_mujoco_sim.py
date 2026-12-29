#!/usr/bin/env python3
"""Launch the AgileX NERO MuJoCo Digital Twin daemon (optionally with interactive 3D viewer).

Examples:
    # Headless daemon + Web Dashboard + 3 virtual cameras at http://127.0.0.1:8091/
    .venv/bin/python scripts/run_mujoco_sim.py

    # With interactive MuJoCo 3D viewer window on desktop + Web Dashboard on :8091
    .venv/bin/python scripts/run_mujoco_sim.py --viewer
"""

from __future__ import annotations

import argparse
import logging
import os
import threading
import time
from pathlib import Path

import uvicorn

from nero_control.backend_mujoco import DEFAULT_SCENE_PATH, MuJoCoNeroBackend
from nero_control.models import SafetyConfig
from nero_control.server import create_app, load_config


def main() -> None:
    parser = argparse.ArgumentParser(description="Run AgileX NERO MuJoCo digital twin")
    parser.add_argument(
        "--config",
        default=str(Path(__file__).resolve().parents[1] / "config" / "bench1_nero.yaml"),
    )
    parser.add_argument("--scene", default=str(DEFAULT_SCENE_PATH))
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8091)
    parser.add_argument(
        "--viewer", action="store_true", help="Open interactive 3D MuJoCo viewer window"
    )
    args = parser.parse_args()

    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")

    # Explicitly select desktop GLFW when --viewer is requested so headless EGL never collides
    if args.viewer:
        os.environ["MUJOCO_GL"] = "glfw"

    raw_cfg = load_config(args.config)
    safety_cfg = SafetyConfig.model_validate(raw_cfg.get("safety", {}))
    backend = MuJoCoNeroBackend(
        safety_cfg,
        scene_path=Path(args.scene),
        # In --viewer mode, disable separate headless EGL renderer so GLFW owns the display cleanly;
        # headless mode keeps full EGL offscreen rendering for dashboard virtual cameras.
        enable_renderer=not args.viewer,
    )
    app = create_app(backend=backend, safety_cfg=safety_cfg, camera_stream="bench1_cam")

    if not args.viewer:
        uvicorn.run(app, host=args.host, port=args.port, log_level="info")
        return

    import mujoco
    import mujoco.viewer

    server = uvicorn.Server(uvicorn.Config(app, host=args.host, port=args.port, log_level="info"))
    t = threading.Thread(target=server.run, name="nero-sim-http", daemon=True)
    t.start()

    while backend.model is None or backend.data is None:
        time.sleep(0.05)

    # Give passive viewer its OWN MjData so mj_copyDataVisual never races with 200 Hz mj_step
    viewer_data = mujoco.MjData(backend.model)
    backend.copy_state_to(viewer_data)

    print(f"MuJoCo 3D viewer + Dashboard live at http://{args.host}:{args.port}/")
    with mujoco.viewer.launch_passive(backend.model, viewer_data) as viewer:
        while viewer.is_running() and not server.should_exit:
            backend.copy_state_to(viewer_data)
            viewer.sync()
            time.sleep(1.0 / 30.0)

    server.should_exit = True
    t.join(timeout=3.0)


if __name__ == "__main__":
    main()
