"""MuJoCo simulation adapter — FAIRINO SDK-compatible API.

Wraps fairino-control/robot/sim_robot.SimRobot (MuJoCo PD physics)
to provide GetActualJointPosDegree(), MoveJ(), MoveL() etc.
so that server.py can run sequences in physics simulation without
connecting to the real robot.

TCP coordinates are in robot base frame (mm, deg) — same as real SDK.

Usage:
    from mujoco_adapter import MuJoCoSimRobot
    robot = MuJoCoSimRobot()  # uses default scene XML
"""
import math
import sys
import time

import numpy as np

_FC_PATH = "/home/kimminju/git/OPR/fairino-control"
_SCENE_XML = "/home/kimminju/git/OPR/fairino-control/description/mjcf/scene_fairino20.xml"
_MAX_JVEL_RAD = math.radians(180.0)  # FR20 approx max joint velocity


def _rot_to_rpy_deg(R):
    """3x3 rotation matrix -> [rx, ry, rz] degrees (intrinsic ZYX)."""
    sy = math.sqrt(R[0, 0]**2 + R[1, 0]**2)
    if sy > 1e-6:
        rx = math.atan2(R[2, 1], R[2, 2])
        ry = math.atan2(-R[2, 0], sy)
        rz = math.atan2(R[1, 0], R[0, 0])
    else:
        rx = math.atan2(-R[1, 2], R[1, 1])
        ry = math.atan2(-R[2, 0], sy)
        rz = 0.0
    return [math.degrees(rx), math.degrees(ry), math.degrees(rz)]


def _rpy_deg_to_rot(rx_d, ry_d, rz_d):
    """RPY degrees -> 3x3 rotation matrix.  R = Rz * Ry * Rx."""
    rx, ry, rz = math.radians(rx_d), math.radians(ry_d), math.radians(rz_d)
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)
    return np.array([
        [cz*cy,  cz*sy*sx - sz*cx,  cz*sy*cx + sz*sx],
        [sz*cy,  sz*sy*sx + cz*cx,  sz*sy*cx - cz*sx],
        [-sy,    cy*sx,             cy*cx            ],
    ])


class MuJoCoSimRobot:
    """FAIRINO SDK-compatible wrapper around MuJoCo SimRobot.

    - MoveJ: S-curve joint interpolation with PD physics, ~50Hz cache update
    - MoveL: CLIK Cartesian linear motion with PD physics
    - GetActualJointPosDegree/GetActualTCPPose: lock-free cached values
      (safe to call from telemetry thread while motion is running)
    """

    def __init__(self, scene_xml=None):
        if _FC_PATH not in sys.path:
            sys.path.insert(0, _FC_PATH)

        import mujoco
        from robot.sim_robot import SimRobot as _MjSim

        self._mj = mujoco
        xml = scene_xml or _SCENE_XML
        print(f"[MuJoCo] Loading: {xml}")
        self._sim = _MjSim(xml)
        self._sim.connect()

        # Robot base in world frame
        m, d = self._sim.model, self._sim.data
        base_id = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "base_link")
        self._base_pos = d.xpos[base_id].copy() if base_id >= 0 else np.array([0, 0, 0.80])

        # Cached state — updated during motion for live telemetry
        self._joints_deg = [0.0] * 6
        self._tcp_mm_deg = [0.0] * 6
        self._update_cache()
        self._abort = False

        print(f"[MuJoCo] Ready — base={self._base_pos}, "
              f"joints={[f'{v:.1f}' for v in self._joints_deg]}")

    # ── internal ─────────────────────────────────────────────

    def _update_cache(self):
        state = self._sim.get_state()
        self._joints_deg = np.rad2deg(state.q).tolist()
        pos_mm = (state.ee_pos - self._base_pos) * 1000.0
        rpy = _rot_to_rpy_deg(state.ee_rot)
        self._tcp_mm_deg = [pos_mm[0], pos_mm[1], pos_mm[2], rpy[0], rpy[1], rpy[2]]

    # ── state queries ────────────────────────────────────────

    def GetActualJointPosDegree(self):
        return 0, list(self._joints_deg)

    def GetActualTCPPose(self):
        return 0, list(self._tcp_mm_deg)

    def GetForwardKin(self, joints_deg):
        q = np.deg2rad(joints_deg[:6])
        pos, rot = self._sim.forward_kinematics(q)
        pos_mm = (pos - self._base_pos) * 1000.0
        rpy = _rot_to_rpy_deg(rot)
        return 0, [pos_mm[0], pos_mm[1], pos_mm[2], rpy[0], rpy[1], rpy[2]]

    # ── motion commands ──────────────────────────────────────

    def MoveJ(self, joint_pos, tool=0, user=0, desc_pos=None,
              vel=20.0, acc=0.0, ovl=100.0, **kw):
        """MoveJ with S-curve physics.  Blocks until complete.
        Updates cached state ~50Hz for live telemetry."""
        self._abort = False
        q_goal = np.deg2rad(joint_pos[:6])
        q0 = self._sim.get_state().q.copy()
        q1 = np.clip(q_goal, self._sim.q_min, self._sim.q_max)

        max_disp = float(np.max(np.abs(q1 - q0)))
        eff_vel = max(_MAX_JVEL_RAD * (vel / 100.0) * (ovl / 100.0), 0.001)
        duration = max(max_disp / eff_vel, 0.2)
        n_steps = max(int(duration / self._sim.dt), 1)

        # Update cache every ~20ms (50Hz) for smooth telemetry
        steps_per_update = max(1, int(0.02 / self._sim.dt))

        for i in range(n_steps):
            if self._abort:
                self._sim.stop()
                self._update_cache()
                return -1
            s = min((i + 1) / n_steps, 1.0)
            sc = 3.0 * s * s - 2.0 * s * s * s  # cubic S-curve
            self._sim.servo_joint(q0 + (q1 - q0) * sc)
            self._sim.step()
            if (i + 1) % steps_per_update == 0:
                self._update_cache()

        self._update_cache()
        return 0

    def MoveL(self, tcp_pos, tool=0, user=0, vel=20.0, acc=0.0, ovl=100.0, **kw):
        """MoveL via CLIK.  Blocks until complete."""
        self._abort = False
        target_pos = np.array(tcp_pos[:3]) / 1000.0 + self._base_pos
        target_rot = _rpy_deg_to_rot(tcp_pos[3], tcp_pos[4], tcp_pos[5])
        eff_vel = max(1.0 * (vel / 100.0) * (ovl / 100.0), 0.01)

        # CLIK parameters (matching SimRobot.move_linear)
        kp_pos, kp_ori = 25.0, 20.0
        lam = 1e-2
        qd_max = np.deg2rad(160.0)

        state = self._sim.get_state()
        dist = float(np.linalg.norm(target_pos - state.ee_pos))
        duration = max(dist / eff_vel, 0.5)
        n_steps = int(duration / self._sim.dt) + 1
        steps_per_update = max(1, int(0.02 / self._sim.dt))

        q_cmd = state.q.copy()
        mj = self._mj
        sim = self._sim

        for step_i in range(n_steps):
            if self._abort:
                sim.stop()
                self._update_cache()
                return -1

            J = sim.jacobian(q_cmd)
            ik_d = sim._ik_data
            ik_d.qpos[sim._qadr] = q_cmd
            mj.mj_kinematics(sim.model, ik_d)
            ee_pos = ik_d.site_xpos[sim._ee_site]
            ee_rot = ik_d.site_xmat[sim._ee_site].reshape(3, 3)

            qt = np.zeros(4)
            w = np.zeros(3)
            mj.mju_mat2Quat(qt, (target_rot @ ee_rot.T).flatten())
            mj.mju_quat2Vel(w, qt, 1.0)

            e = np.concatenate([kp_pos * (target_pos - ee_pos), kp_ori * w])
            qd = J.T @ np.linalg.solve(J @ J.T + lam * lam * np.eye(6), e)
            qd = np.clip(qd, -qd_max, qd_max)
            q_cmd = np.clip(q_cmd + qd * sim.dt, sim.q_min, sim.q_max)

            sim.servo_joint(q_cmd)
            sim.step()

            if (step_i + 1) % steps_per_update == 0:
                self._update_cache()

            if float(np.linalg.norm(target_pos - sim.data.site_xpos[sim._ee_site])) < 0.003:
                break

        self._update_cache()
        return 0

    # ── safety / utility ─────────────────────────────────────

    def SingularAvoidStart(self, **kw):
        return 0

    def SingularAvoidEnd(self):
        return 0

    def MoveGripper(self, *args, **kw):
        time.sleep(0.5)
        return 0

    def ImmStopJOG(self):
        self._abort = True
        self._sim.stop()
        return 0

    def StopMotion(self):
        self._abort = True
        self._sim.stop()
        return 0
