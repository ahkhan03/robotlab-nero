# `nero_control` — AgileX NERO L1+L2 Control Stack, Dashboard & MuJoCo Digital Twin

Unified L1+L2 control daemon, safety gate, LAN API, live Web Dashboard, Python SDK (`NeroClient`), and **MuJoCo digital twin** for the Room 805 Bench 1 **AgileX NERO 7-DOF** collaborative arm + AGX claw gripper.

> **New here / setting up simulation?** Start with the **[MuJoCo Simulation & Student Onboarding Guide](docs/SIM_GUIDE.md)**.

---

## Architecture

| Layer | Where It Runs | Role |
|---|---|---|
| **L0** | NERO Onboard MCU (`fw v1.21`) | 1 kHz+ joint FOC, brakes, onboard `move_j`/`move_p`/`move_l`/`move_c` planners, gripper FOC |
| **L1 + L2** | `pi-nero` (`:8090`, `--backend hardware`) **OR** PC (`:8091`, `--backend mujoco`) | Exclusive bus/physics owner, single-writer lease + dead-man watchdog, 3-tier orientation-aware Z-floor (`0.008 mm` URDF-verified FK), two-stage slow park, 50 Hz guarded `STREAM_JS`, REST/WS API, camera bridge, and Web Dashboard |
| **L3** | Workstations / Student PCs | `NeroClient` scripts, pick-and-place, VLA/AI policies, SNN-QP controllers — swap sim ↔ real via one `--url` |

---

## Quick Start

### 1. MuJoCo Digital Twin (Local PC — Sim First)
```bash
python3 scripts/fetch_assets.py
uv venv .venv --python /usr/bin/python3
uv pip install --python .venv/bin/python -e ".[dev,sim]"

# Terminal 1: Start MuJoCo server + dashboard (http://127.0.0.1:8091/)
.venv/bin/python scripts/run_mujoco_sim.py --viewer   # omit --viewer for browser virtual cameras

# Terminal 2: Run starter examples
.venv/bin/python examples/01_read_state.py
.venv/bin/python examples/02_pick_and_place.py
.venv/bin/python examples/03_stream_js_wave.py
```
See [docs/SIM_GUIDE.md](docs/SIM_GUIDE.md) for the full onboarding walkthrough and safety rules.

### 2. Deploy to Bench 1 Hardware Controller (`pi-nero`) — Maintainer Only

> **Note for students — do NOT run the commands in this section or anything under `deploy/`.**  
> The `pi-nero` hardware daemon (`http://192.168.50.102:8090/`) is already managed and running as a `systemd` service by the lab maintainer. Students should only run the local **MuJoCo Digital Twin** above and connect their `NeroClient` scripts to `:8091` (sim) or `:8090` (real arm, once cleared).

```bash
bash deploy/deploy_pi.sh pi-nero
```
- Real robot dashboard & API: `http://192.168.50.102:8090/` (`nero-control.service` + `go2rtc.service`)
- Live end-to-end hardware check: `.venv/bin/python scripts/verify_live_bench1.py`

---

## Repository Layout
```text
nero_control/
├── README.md                  # Overview & quick start
├── docs/SIM_GUIDE.md          # Student onboarding & MuJoCo simulation guide
├── config/bench1_nero.yaml    # Bench 1 calibrated poses, Z-floors, joint & speed limits
├── scenes/bench1_nero.xml     # MuJoCo Bench 1 scene (tabletop, pick cubes, 3 virtual cams)
├── examples/                  # Starter L3 scripts (read state, pick-and-place, 50 Hz STREAM_JS)
├── scripts/                   # Asset fetcher, MuJoCo launcher, live hardware verifier
├── deploy/                    # pi-nero systemd units, go2rtc template, rsync deploy script
├── src/nero_control/          # L1 hardware/MuJoCo backends, L2 safety/controller, server, client, UI
└── tests/                     # pytest suite (FK, 3-tier safety, REST/WS API, MuJoCo physics & IK)
```
