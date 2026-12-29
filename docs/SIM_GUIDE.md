# AgileX NERO MuJoCo Simulation & Student Onboarding Guide

Before running code on the physical Bench 1 **AgileX NERO 7-DOF** arm (`http://192.168.50.102:8090`), every controller, trajectory, and pick-and-place script must first be verified in the **MuJoCo digital twin** (`http://127.0.0.1:8091`).

Both servers expose the **exact same L2 safety gate, REST/WebSocket API, Web Dashboard, and `NeroClient` Python interface** — transferring a verified script from simulation to real hardware is a single `--url` switch.

---

## 1. One-Time Setup (`uv`, Linux / macOS / Windows)

Install [`uv`](https://docs.astral.sh/uv/) if you do not have it yet, then run:

```bash
git clone https://github.com/ahkhan03/robotlab-nero.git
cd robotlab-nero

# 1. Download official AgileX NERO MuJoCo MJCF + meshes (~24 MB)
python3 scripts/fetch_assets.py

# 2. Create isolated venv with MuJoCo + dev tools
uv venv .venv --python 3.12   # or /usr/bin/python3
uv pip install --python .venv/bin/python -e ".[dev,sim]"

# 3. Run unit + MuJoCo physics/IK tests (11 tests)
.venv/bin/pytest -v
```

*(Tip on mainland China campus networks: if PyPI is slow, add `--index-url https://pypi.tuna.tsinghua.edu.cn/simple` to `uv pip install`.)*

---

## 2. Running the MuJoCo Server (Terminal 1)

You have two ways to run the simulator — both serve the full REST/WebSocket API and live dashboard at **`http://127.0.0.1:8091/`**:

### Option A — Interactive 3D Desktop Viewer (Recommended on a PC with a monitor)
```bash
.venv/bin/python scripts/run_mujoco_sim.py --viewer
```
- Opens a native 3D MuJoCo window where you can orbit/zoom/inspect contacts in real time.
- Open **`http://127.0.0.1:8091/`** in your browser alongside it to click **Take Control → Enable → Go Ready**, nudge joints, control the gripper, and watch live telemetry & safety events.

### Option B — Headless Mode with Browser Virtual Cameras (Great over SSH / Remote)
```bash
.venv/bin/python scripts/run_mujoco_sim.py
```
- Runs headless offscreen EGL rendering and streams **3 live virtual cameras** (`Bench 1 Side`, `Overhead Workbench`, `3/4 Isometric`) directly inside **`http://127.0.0.1:8091/`**.

---

## 3. Running the Starter Examples (Terminal 2)

Keep the MuJoCo server running in **Terminal 1**, then run any example in **Terminal 2**:

```bash
# 1. Read-only telemetry (no lease needed)
.venv/bin/python examples/01_read_state.py

# 2. Full pick-and-place of the red cube on Bench 1
.venv/bin/python examples/02_pick_and_place.py

# 3. 50 Hz guarded STREAM_JS wave + dead-man watchdog demo
.venv/bin/python examples/03_stream_js_wave.py
```

Every example accepts `--url`. Once your script runs cleanly in MuJoCo (zero safety rejections, zero tabletop contacts, smooth parking), you run the exact same code on the physical arm by changing only the URL:
```bash
.venv/bin/python examples/01_read_state.py --url http://192.168.50.102:8090
```

---

## 4. Safety Architecture You Must Understand

The L2 daemon enforces these rules **locally on every command** (in both sim and real hardware):

1. **Single-Writer Motion Lease & Watchdog:**
   - Anyone can read `/api/state` or watch `/ws/state` at any time.
   - Sending motion commands requires holding the active **Lease** (`with NeroClient(...) as cli:` acquires it and sends automatic heartbeats).
   - If your script crashes or stops streaming `/ws/stream` packets for `> 250 ms`, the L2 watchdog automatically decelerates the arm to a smooth hold.
   - **HOLD** (`/api/hold`), **E-STOP** (`/api/estop`), and **Slow Park** (`/api/park`) always work preemptively even without the lease.

2. **Orientation-Aware 3-Tier Z-Floor:**
   - The tabletop sits at `z_table = -0.0094 m` in NERO's base frame; the mounted claw tip extends `[-0.1733, 0, -0.0235] m` from the firmware flange frame.
   - **Normal mode (default):** `z_tip - z_table >= +20 mm` AND `z_flange >= +45 mm` (speed capped at `40%`).
   - **Slow-pick mode (`FloorMode.PICK`):** `z_tip - z_table >= +5 mm` AND `z_flange >= +45 mm` (speed capped at `15%`).
   - **Two-stage slow park (`cli.park()`):** closes gripper → moves to pre-park (`15%`) → slow descent (`5%`) → disarms brakes cleanly.

3. **4 Control Surfaces (`NeroClient`):**
   - **Lifecycle:** `enable()`, `disable()`, `go_ready()`, `park()`, `hold()`, `estop()`
   - **Guarded Firmware Moves:** `move_j()`, `move_p()`, `move_l()` (linear Cartesian), `move_c()` (`<180°` arc), `gripper(width_m, force_n)`
   - **High-Rate Guarded Streaming:** `with cli.open_stream() as s: s.send(joints_deg=...)` (50 Hz `move_js` with C² smoothstep ramp-in, vel/acc limits, and live FK Z-floor barrier)

---

## 5. Sim-to-Real Readiness Checklist (Before Touching Bench 1)
- [ ] Script runs end-to-end against `http://127.0.0.1:8091` with **zero `422` safety rejections** and **zero `table_contact` faults**.
- [ ] All tabletop approaches use `move_l` + `FloorMode.PICK` at `<= 15%` speed.
- [ ] Script handles `Ctrl+C` cleanly (calls `cli.hold()` or exits `with NeroClient(...)` cleanly) and finishes with `cli.park(disarm=True)`.
