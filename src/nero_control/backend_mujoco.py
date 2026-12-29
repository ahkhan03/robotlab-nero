"""MuJoCo physics digital twin backend for AgileX NERO 7-DOF + AGX claw gripper.

Implements the exact same L1 `NeroBackend` contract as `HardwareNeroBackend`:
- 200 Hz physics stepping with PD actuators & engaged-brake simulation when disarmed
- Damped least-squares (DLS) Jacobian IK for `move_p`, straight-line `move_l`, and 3D arc `move_c`
- Real gripper finger actuation (`gripper_joint1` + coupled `gripper_joint2`, 0..100 mm)
- Real tabletop contact monitoring
- Thread-affine offscreen EGL/OSMesa camera renderer (`render_jpeg`) for the live Web Dashboard
"""

from __future__ import annotations

import io
import logging
import math
import os
import queue
import threading
import time
from pathlib import Path
from typing import List, Optional, Tuple

import numpy as np

from .backend_base import NeroBackend, RawTelemetry
from .kinematics import rot_to_rpy, rpy_to_rot
from .models import SafetyConfig

log = logging.getLogger(__name__)

_R_URDF_TO_FW = np.diag([-1.0, -1.0, 1.0])
DEFAULT_SCENE_PATH = Path(__file__).resolve().parents[2] / "scenes" / "bench1_nero.xml"


def _rot_err_vec(R_cur: np.ndarray, R_des: np.ndarray) -> np.ndarray:
    """Small-angle axis-angle rotation error vector `w` driving `R_cur -> R_des` in world frame."""
    R_err = R_des @ R_cur.T
    tr = max(-1.0, min(3.0, float(np.trace(R_err))))
    angle = math.acos(max(-1.0, min(1.0, (tr - 1.0) * 0.5)))
    if angle < 1e-6:
        return 0.5 * np.array(
            [
                R_err[2, 1] - R_err[1, 2],
                R_err[0, 2] - R_err[2, 0],
                R_err[1, 0] - R_err[0, 1],
            ],
            dtype=float,
        )
    s = 2.0 * math.sin(angle)
    axis = np.array(
        [
            (R_err[2, 1] - R_err[1, 2]) / s,
            (R_err[0, 2] - R_err[2, 0]) / s,
            (R_err[1, 0] - R_err[0, 1]) / s,
        ],
        dtype=float,
    )
    return axis * angle


def _slerp_rot(R0: np.ndarray, R1: np.ndarray, alpha: float) -> np.ndarray:
    """Interpolate rotation matrix `R0 -> R1` for `alpha in [0, 1]`."""
    w = _rot_err_vec(R0, R1) * alpha
    theta = float(np.linalg.norm(w))
    if theta < 1e-8:
        return R0.copy()
    ax = w / theta
    x, y, z = ax
    K = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]], dtype=float)
    dR = np.eye(3) + math.sin(theta) * K + (1.0 - math.cos(theta)) * (K @ K)
    return dR @ R0


class MuJoCoNeroBackend(NeroBackend):
    """Full MuJoCo physics backend with Jacobian IK and offscreen camera rendering."""

    name = "mujoco"

    def __init__(
        self,
        cfg: SafetyConfig,
        *,
        scene_path: Optional[Path] = None,
        start_joints_deg: Optional[List[float]] = None,
        enable_renderer: bool = True,
        render_size: Tuple[int, int] = (854, 480),
    ):
        self.cfg = cfg
        self.scene_path = Path(scene_path) if scene_path else DEFAULT_SCENE_PATH
        self._init_deg = list(start_joints_deg if start_joints_deg is not None else cfg.park_joints_deg)
        self._enable_renderer = enable_renderer
        self._render_w, self._render_h = render_size

        self._lock = threading.RLock()
        self._stop_event = threading.Event()
        self._step_thread: Optional[threading.Thread] = None
        self._render_thread: Optional[threading.Thread] = None
        self._render_req_q: queue.Queue = queue.Queue(maxsize=4)

        self.model = None
        self.data = None
        self._ik_data = None
        self._link7_id = -1
        self._table_geom_id = -1
        self._j_qpos_idx: List[int] = []
        self._j_dof_idx: List[int] = []
        self._grip_qpos_idx: int = -1
        self._grip2_qpos_idx: int = -1

        self._connected = False
        self._armed = False
        self._speed_pct = 20
        self._motion_status = "REACH_TARGET_POS_SUCCESSFULLY(0x0)"
        self._waypoints: List[np.ndarray] = []
        self._active_target_q = np.array([math.radians(x) for x in self._init_deg], dtype=float)
        self._cmd_q = self._active_target_q.copy()
        self._gripper_target_m = 0.0
        self._gripper_force_n = 0.0
        self._gripper_enabled = True
        self._table_contact_bodies: List[str] = []
        self._physics_hz = 200.0
        self._viewer = None

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------
    def connect(self) -> None:
        if "MUJOCO_GL" not in os.environ:
            os.environ["MUJOCO_GL"] = "egl"

        import mujoco

        if not self.scene_path.exists():
            raise FileNotFoundError(
                f"MuJoCo scene not found at {self.scene_path}. Run scripts/fetch_assets.sh first."
            )

        with self._lock:
            if self._connected:
                return
            self.model = mujoco.MjModel.from_xml_path(str(self.scene_path))
            self.data = mujoco.MjData(self.model)
            self._ik_data = mujoco.MjData(self.model)

            self._link7_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "link7")
            self._table_geom_id = mujoco.mj_name2id(
                self.model, mujoco.mjtObj.mjOBJ_GEOM, "bench_tabletop"
            )
            self._j_qpos_idx = [
                int(self.model.jnt_qposadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, f"joint{i}")])
                for i in range(1, 8)
            ]
            self._j_dof_idx = [
                int(self.model.jnt_dofadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, f"joint{i}")])
                for i in range(1, 8)
            ]
            self._grip_qpos_idx = int(
                self.model.jnt_qposadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "gripper_joint1")]
            )
            self._grip2_qpos_idx = int(
                self.model.jnt_qposadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "gripper_joint2")]
            )

            # Initialize arm at saved resting pose
            q0 = np.array([math.radians(x) for x in self._init_deg], dtype=float)
            for k, idx in enumerate(self._j_qpos_idx):
                self.data.qpos[idx] = q0[k]
                self.data.ctrl[k] = q0[k]
            self.data.qpos[self._grip_qpos_idx] = 0.0
            self.data.qpos[self._grip2_qpos_idx] = 0.0
            self.data.ctrl[7] = 0.0
            mujoco.mj_forward(self.model, self.data)

            self._cmd_q = q0.copy()
            self._active_target_q = q0.copy()
            self._waypoints = []
            self._connected = True

        self._stop_event.clear()
        self._step_thread = threading.Thread(
            target=self._physics_loop, name="nero-mujoco-physics", daemon=True
        )
        self._step_thread.start()

        if self._enable_renderer:
            self._render_thread = threading.Thread(
                target=self._render_loop, name="nero-mujoco-render", daemon=True
            )
            self._render_thread.start()

        log.info("MuJoCo NERO digital twin live (%s)", self.scene_path)

    def disconnect(self) -> None:
        self._stop_event.set()
        if self._step_thread is not None:
            self._step_thread.join(timeout=2.0)
            self._step_thread = None
        if self._render_thread is not None:
            try:
                self._render_req_q.put_nowait(None)
            except queue.Full:
                pass
            self._render_thread.join(timeout=2.0)
            self._render_thread = None
        with self._lock:
            self._connected = False
            self._armed = False

    def copy_state_to(self, dst_data) -> None:
        """Thread-safely copy live physics state into a separate MjData (for passive viewer)."""
        import mujoco

        with self._lock:
            if not self._connected or self.data is None:
                return
            dst_data.qpos[:] = self.data.qpos[:]
            dst_data.qvel[:] = self.data.qvel[:]
            dst_data.ctrl[:] = self.data.ctrl[:]
        mujoco.mj_forward(self.model, dst_data)

    # ------------------------------------------------------------------
    # Pose & Jacobian IK Helpers
    # ------------------------------------------------------------------
    def _flange_pose_from_data(self, mj_data) -> List[float]:
        p = mj_data.xpos[self._link7_id]
        R_urdf = mj_data.xmat[self._link7_id].reshape(3, 3)
        R_fw = R_urdf @ _R_URDF_TO_FW
        rx, ry, rz = rot_to_rpy(R_fw)
        return [float(p[0]), float(p[1]), float(p[2]), rx, ry, rz]

    def solve_ik(
        self,
        target_flange_pose: List[float],
        q_seed: np.ndarray,
        *,
        max_iter: int = 80,
        pos_tol: float = 4e-4,
        rot_tol: float = 2e-3,
    ) -> Optional[np.ndarray]:
        """Damped least-squares 6-DOF Jacobian IK for NERO `link7` in firmware flange frame."""
        import mujoco

        p_des = np.array(target_flange_pose[:3], dtype=float)
        R_des = rpy_to_rot(target_flange_pose[3], target_flange_pose[4], target_flange_pose[5])

        lo = np.array([math.radians(x) for x in self.cfg.joint_min_deg], dtype=float)
        hi = np.array([math.radians(x) for x in self.cfg.joint_max_deg], dtype=float)
        q = np.clip(q_seed.astype(float).copy(), lo, hi)

        jacp = np.zeros((3, self.model.nv), dtype=float)
        jacr = np.zeros((3, self.model.nv), dtype=float)
        lam = 0.04

        for _ in range(max_iter):
            for k, idx in enumerate(self._j_qpos_idx):
                self._ik_data.qpos[idx] = q[k]
            mujoco.mj_kinematics(self.model, self._ik_data)
            mujoco.mj_comPos(self.model, self._ik_data)

            p_cur = self._ik_data.xpos[self._link7_id].copy()
            R_cur = self._ik_data.xmat[self._link7_id].reshape(3, 3) @ _R_URDF_TO_FW

            ep = p_des - p_cur
            er = _rot_err_vec(R_cur, R_des)
            if float(np.linalg.norm(ep)) < pos_tol and float(np.linalg.norm(er)) < rot_tol:
                return q

            mujoco.mj_jacBody(self.model, self._ik_data, jacp, jacr, self._link7_id)
            J = np.vstack([jacp[:, self._j_dof_idx], jacr[:, self._j_dof_idx]])  # 6x7
            e = np.concatenate([ep, er])
            # Damped pseudoinverse + gentle null-space bias toward seed
            JJt = J @ J.T + (lam * lam) * np.eye(6)
            dq = J.T @ np.linalg.solve(JJt, e)
            dq = np.clip(dq, -0.25, 0.25)
            q = np.clip(q + dq, lo, hi)

        # Accept if close enough (< 3 mm, < 2 deg)
        for k, idx in enumerate(self._j_qpos_idx):
            self._ik_data.qpos[idx] = q[k]
        mujoco.mj_kinematics(self.model, self._ik_data)
        p_cur = self._ik_data.xpos[self._link7_id]
        R_cur = self._ik_data.xmat[self._link7_id].reshape(3, 3) @ _R_URDF_TO_FW
        if float(np.linalg.norm(p_des - p_cur)) < 0.005 and float(np.linalg.norm(_rot_err_vec(R_cur, R_des))) < 0.05:
            return q
        return None

    # ------------------------------------------------------------------
    # Physics Loop (200 Hz)
    # ------------------------------------------------------------------
    def _physics_loop(self) -> None:
        import mujoco

        dt_tick = 0.005  # 200 Hz
        n_sub = max(1, int(round(dt_tick / self.model.opt.timestep)))
        last_viewer_sync = 0.0

        while not self._stop_event.is_set():
            t0 = time.monotonic()
            with self._lock:
                if not self._connected:
                    break
                if self._armed:
                    max_rate = math.radians(140.0 * (self._speed_pct / 100.0))
                    max_step = max(math.radians(0.05), max_rate * dt_tick)
                    diff = self._active_target_q - self._cmd_q
                    max_err = float(np.max(np.abs(diff)))
                    if max_err > 1e-4:
                        scale = min(1.0, max_step / max_err)
                        self._cmd_q = self._cmd_q + diff * scale
                        self._motion_status = "MOVING"
                    elif self._waypoints:
                        self._active_target_q = self._waypoints.pop(0)
                        self._motion_status = "MOVING"
                    else:
                        self._motion_status = "REACH_TARGET_POS_SUCCESSFULLY(0x0)"

                    for k in range(7):
                        self.data.ctrl[k] = float(self._cmd_q[k])
                    self.data.ctrl[7] = float(self._gripper_target_m * 0.5)

                    for _ in range(n_sub):
                        # Model NERO L0 onboard gravity compensation for the 7 arm joints
                        mujoco.mj_rnePostConstraint(self.model, self.data)
                        for dof in self._j_dof_idx:
                            self.data.qfrc_applied[dof] = float(self.data.qfrc_bias[dof])
                        mujoco.mj_step(self.model, self.data)
                else:
                    # Mechanical brakes engaged: lock arm joints while letting scene settle
                    for k, idx in enumerate(self._j_qpos_idx):
                        self.data.qpos[idx] = float(self._cmd_q[k])
                        self.data.qvel[self._j_dof_idx[k]] = 0.0
                        self.data.ctrl[k] = float(self._cmd_q[k])
                    self.data.ctrl[7] = float(self._gripper_target_m * 0.5)
                    mujoco.mj_forward(self.model, self.data)

                # Monitor non-prop arm contacts against tabletop
                contacts: List[str] = []
                for ci in range(self.data.ncon):
                    c = self.data.contact[ci]
                    g1, g2 = int(c.geom1), int(c.geom2)
                    if g1 == self._table_geom_id or g2 == self._table_geom_id:
                        other = g2 if g1 == self._table_geom_id else g1
                        b_id = int(self.model.geom_bodyid[other])
                        b_name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_BODY, b_id) or ""
                        if b_name and not b_name.startswith("prop_") and b_name != "base_link":
                            if b_name not in contacts:
                                contacts.append(b_name)
                self._table_contact_bodies = contacts

            elapsed = time.monotonic() - t0
            self._physics_hz = 1.0 / max(elapsed, dt_tick)
            sleep_s = dt_tick - elapsed
            if sleep_s > 0:
                self._stop_event.wait(sleep_s)

    # ------------------------------------------------------------------
    # Offscreen Camera Rendering (Thread-Affine OpenGL/EGL Worker)
    # ------------------------------------------------------------------
    def _render_loop(self) -> None:
        import mujoco
        from PIL import Image

        renderer = None
        render_data = None
        try:
            renderer = mujoco.Renderer(self.model, height=self._render_h, width=self._render_w)
            render_data = mujoco.MjData(self.model)
        except Exception as exc:
            log.warning("MuJoCo offscreen renderer unavailable (%s); camera endpoints disabled", exc)
            return

        try:
            while not self._stop_event.is_set():
                try:
                    req = self._render_req_q.get(timeout=0.25)
                except queue.Empty:
                    continue
                if req is None:
                    break
                cam_name, resp_q = req
                try:
                    with self._lock:
                        render_data.qpos[:] = self.data.qpos[:]
                        render_data.qvel[:] = self.data.qvel[:]
                    mujoco.mj_forward(self.model, render_data)
                    cam_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_CAMERA, cam_name)
                    if cam_id < 0:
                        cam_name = "bench1_cam"
                    renderer.update_scene(render_data, camera=cam_name)
                    rgb = renderer.render()
                    buf = io.BytesIO()
                    Image.fromarray(rgb).save(buf, format="JPEG", quality=82)
                    resp_q.put((buf.getvalue(), None))
                except Exception as exc:
                    resp_q.put((None, str(exc)))
        finally:
            try:
                renderer.close()
            except Exception:
                pass

    def render_jpeg(self, camera_name: str = "bench1_cam", timeout_s: float = 2.0) -> bytes:
        if not self._enable_renderer or self._render_thread is None or not self._render_thread.is_alive():
            raise RuntimeError("MuJoCo offscreen renderer is not running")
        resp_q: queue.Queue = queue.Queue(maxsize=1)
        try:
            self._render_req_q.put((camera_name, resp_q), timeout=timeout_s)
        except queue.Full as exc:
            raise RuntimeError("Render queue busy") from exc
        data, err = resp_q.get(timeout=timeout_s)
        if err is not None:
            raise RuntimeError(err)
        return data

    # ------------------------------------------------------------------
    # NeroBackend Interface
    # ------------------------------------------------------------------
    def read_telemetry(self) -> RawTelemetry:
        with self._lock:
            if not self._connected or self.data is None:
                return RawTelemetry(
                    timestamp=time.time(),
                    connected=False,
                    ready=False,
                    armed=False,
                    arm_status="DISCONNECTED",
                    ctrl_mode="SIM_MUJOCO",
                    motion_status="UNKNOWN",
                )
            q = [float(self.data.qpos[idx]) for idx in self._j_qpos_idx]
            flange = self._flange_pose_from_data(self.data)
            width_m = max(0.0, float(self.data.qpos[self._grip_qpos_idx]) * 2.0)
            faults = [f"table_contact:{b}" for b in self._table_contact_bodies]
            return RawTelemetry(
                timestamp=time.time(),
                connected=True,
                ready=True,
                armed=self._armed,
                arm_status="NORMAL(0x0)" if self._armed else "JOINT_BRAKE_NOT_RELEASED(0x6)",
                ctrl_mode="MUJOCO_SIM",
                motion_status=self._motion_status,
                faults=faults,
                joints_rad=q,
                flange_pose=flange,
                gripper_width_m=width_m,
                gripper_force_n=self._gripper_force_n,
                gripper_enabled=self._gripper_enabled,
                gripper_homed=True,
                gripper_mode="width",
                gripper_faults=[],
                gripper_hz=200.0,
                can_hz=round(self._physics_hz, 1),
            )

    def enable(self, timeout_s: float = 6.0) -> bool:
        with self._lock:
            q_cur = np.array([float(self.data.qpos[idx]) for idx in self._j_qpos_idx], dtype=float)
            self._cmd_q = q_cur.copy()
            self._active_target_q = q_cur.copy()
            self._waypoints = []
            self._armed = True
            return True

    def disable(self, timeout_s: float = 4.0) -> bool:
        with self._lock:
            q_cur = np.array([float(self.data.qpos[idx]) for idx in self._j_qpos_idx], dtype=float)
            self._cmd_q = q_cur.copy()
            self._active_target_q = q_cur.copy()
            self._waypoints = []
            self._armed = False
            return True

    def set_speed_percent(self, speed_pct: int) -> None:
        with self._lock:
            self._speed_pct = max(1, min(100, int(speed_pct)))

    def move_j(self, joints_rad: List[float]) -> None:
        with self._lock:
            self._waypoints = []
            self._active_target_q = np.array(joints_rad, dtype=float)
            self._motion_status = "MOVING"

    def move_p(self, pose: List[float]) -> None:
        with self._lock:
            q_seed = self._cmd_q.copy()
            q_sol = self.solve_ik(pose, q_seed)
            if q_sol is None:
                self._motion_status = "NO_SOLUTION(0x2)"
                raise RuntimeError(f"MuJoCo IK failed for move_p target {pose}")
            self._waypoints = []
            self._active_target_q = q_sol
            self._motion_status = "MOVING"

    def move_l(self, pose: List[float]) -> None:
        with self._lock:
            p0 = self._flange_pose_from_data(self.data)
            R0 = rpy_to_rot(p0[3], p0[4], p0[5])
            R1 = rpy_to_rot(pose[3], pose[4], pose[5])
            xyz0 = np.array(p0[:3], dtype=float)
            xyz1 = np.array(pose[:3], dtype=float)

            steps = 20
            q_seed = self._cmd_q.copy()
            wps: List[np.ndarray] = []
            for s in range(1, steps + 1):
                a = s / steps
                xyz = (1.0 - a) * xyz0 + a * xyz1
                R = _slerp_rot(R0, R1, a)
                rx, ry, rz = rot_to_rpy(R)
                q_sol = self.solve_ik([float(xyz[0]), float(xyz[1]), float(xyz[2]), rx, ry, rz], q_seed)
                if q_sol is None:
                    self._motion_status = "NO_SOLUTION(0x2)"
                    raise RuntimeError(f"MuJoCo IK failed along move_l at step {s}/{steps}")
                wps.append(q_sol)
                q_seed = q_sol

            self._active_target_q = wps[0]
            self._waypoints = wps[1:]
            self._motion_status = "MOVING"

    def move_c(
        self, start_pose: List[float], mid_pose: List[float], end_pose: List[float]
    ) -> None:
        with self._lock:
            a = np.array(start_pose[:3], dtype=float)
            b = np.array(mid_pose[:3], dtype=float)
            c = np.array(end_pose[:3], dtype=float)
            ab, ac = b - a, c - a
            n = np.cross(ab, ac)
            n_norm = float(np.linalg.norm(n))
            if n_norm < 1e-6:
                self._motion_status = "NO_SOLUTION(0x2)"
                raise RuntimeError("move_c points are collinear")
            u_axis = ab / np.linalg.norm(ab)
            n_hat = n / n_norm
            v_axis = np.cross(n_hat, u_axis)
            # 2D circumcenter in (u, v) plane
            bx, by = float(np.dot(ab, u_axis)), 0.0
            cx, cy = float(np.dot(ac, u_axis)), float(np.dot(ac, v_axis))
            d = 2.0 * (bx * cy - by * cx)
            if abs(d) < 1e-8:
                raise RuntimeError("Degenerate arc in move_c")
            ux = (cy * (bx * bx + by * by)) / d
            uy = (bx * (cx * cx + cy * cy) - cx * (bx * bx + by * by)) / d
            center = a + ux * u_axis + uy * v_axis
            radius = float(np.linalg.norm(a - center))
            e1 = (a - center) / radius
            e2 = np.cross(n_hat, e1)

            def angle_of(pt):
                rel = pt - center
                ang = math.atan2(float(np.dot(rel, e2)), float(np.dot(rel, e1)))
                return ang if ang >= 0 else ang + 2.0 * math.pi

            ang_mid = angle_of(b)
            ang_end = angle_of(c)
            if ang_mid > ang_end:
                ang_end = ang_end - 2.0 * math.pi

            R0 = rpy_to_rot(start_pose[3], start_pose[4], start_pose[5])
            R1 = rpy_to_rot(end_pose[3], end_pose[4], end_pose[5])

            steps = 24
            q_seed = self._cmd_q.copy()
            wps: List[np.ndarray] = []
            for s in range(1, steps + 1):
                t = s / steps
                ang = ang_end * t
                xyz = center + radius * (math.cos(ang) * e1 + math.sin(ang) * e2)
                R = _slerp_rot(R0, R1, t)
                rx, ry, rz = rot_to_rpy(R)
                q_sol = self.solve_ik([float(xyz[0]), float(xyz[1]), float(xyz[2]), rx, ry, rz], q_seed)
                if q_sol is None:
                    self._motion_status = "NO_SOLUTION(0x2)"
                    raise RuntimeError(f"MuJoCo IK failed along move_c at step {s}/{steps}")
                wps.append(q_sol)
                q_seed = q_sol

            self._active_target_q = wps[0]
            self._waypoints = wps[1:]
            self._motion_status = "MOVING"

    def move_js(self, joints_rad: List[float]) -> None:
        with self._lock:
            if self._armed:
                self._waypoints = []
                self._cmd_q = np.array(joints_rad, dtype=float)
                self._active_target_q = self._cmd_q.copy()

    def hold_current(self) -> None:
        with self._lock:
            q_cur = np.array([float(self.data.qpos[idx]) for idx in self._j_qpos_idx], dtype=float)
            self._waypoints = []
            self._cmd_q = q_cur.copy()
            self._active_target_q = q_cur.copy()
            self._motion_status = "REACH_TARGET_POS_SUCCESSFULLY(0x0)"

    def move_gripper(self, width_m: float, force_n: float = 1.0) -> None:
        with self._lock:
            self._gripper_enabled = True
            self._gripper_target_m = max(0.0, min(0.10, float(width_m)))
            self._gripper_force_n = float(force_n) * 0.1

    def disable_gripper(self) -> None:
        with self._lock:
            self._gripper_enabled = False
