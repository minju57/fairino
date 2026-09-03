#!/usr/bin/env python3
"""FAIRINO FR20 Web UI — HTTP + WebSocket server.

Usage:
    cd fairino-python-sdk/linux
    python web_ui/server.py              # 실제 로봇 연결
    python web_ui/server.py --sim        # 간단 FK 시뮬 (의존성 없음)
    python web_ui/server.py --mujoco     # MuJoCo 물리 시뮬 (정확한 PD제어+CLIK)
"""
import asyncio
import http.server
import json
import math
import os
import sys
import threading
import time
import xmlrpc.client

# fairino 패키지 import를 위해 부모 디렉토리(linux/) 추가
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

try:
    import websockets
except ImportError:
    print("websockets 미설치: pip install websockets")
    sys.exit(1)

ROBOT_IP   = '192.168.58.2'
WS_PORT    = 8765
HTTP_PORT  = 8090
TELEM_HZ   = 20
MAX_VEL    = 20         # 속도 상한 (%)
HOME_DEG   = [0.0, -90.0, 125.0, -125.0, -90.0, 0.0]
APPROACH_VEL = 5        # HOME 접근 속도 (%)
APPROACH_OVL = 30       # HOME 접근 오버라이드 (%)
POSES_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'poses.json')


# ═══════════════════════════════════════════════════════════════
#  FR20 Forward Kinematics (URDF-based, for simulation)
# ═══════════════════════════════════════════════════════════════

_FK_CHAIN = [
    # (origin_xyz_m, origin_rpy_rad, rotation_axis)
    ((0, 0, 0),       (0, 0, 0),              (0, 0, 1)),  # j1
    ((0, 0, 0.215),   (math.pi/2, 0, 0),      (0, 0, 1)),  # j2
    ((-1, 0, 0),      (0, 0, 0),              (0, 0, 1)),  # j3
    ((-0.716, 0, 0),  (0, 0, 0),              (0, 0, 1)),  # j4
    ((0, 0, 0.16601), (math.pi/2, 0, 0),      (0, 0, 1)),  # j5
    ((0, 0, 0.138),   (-math.pi/2, 0, 0),     (0, 0, 1)),  # j6
]

FR20_MAX_JOINT_VEL = 180.0   # deg/s (approximate max)
FR20_MAX_CART_VEL  = 1000.0  # mm/s  (approximate max)


def ik_numeric(tcp_target, ref_joints, max_iter=500, tol_mm=1.0, tol_deg=1.0):
    """Numerical IK using Jacobian transpose for SimRobot.
    tcp_target: [x_mm, y_mm, z_mm, rx_deg, ry_deg, rz_deg]
    ref_joints: [j1..j6] in deg (seed)
    Returns joint angles (deg) or None."""
    q = [float(v) for v in ref_joints]
    h = 0.001  # finite-diff step (deg)

    for _ in range(max_iter):
        tcp_cur = fk_fr20(q)
        err = [tcp_target[i] - tcp_cur[i] for i in range(6)]

        pos_err = math.sqrt(sum(e * e for e in err[:3]))
        rot_err = math.sqrt(sum(e * e for e in err[3:]))
        if pos_err < tol_mm and rot_err < tol_deg:
            return q

        # Numerical Jacobian (6x6)
        J = [[0.0] * 6 for _ in range(6)]
        for j in range(6):
            qp = list(q)
            qp[j] += h
            tp = fk_fr20(qp)
            for i in range(6):
                J[i][j] = (tp[i] - tcp_cur[i]) / h

        # J^T * err
        JTe = [sum(J[i][j] * err[i] for i in range(6)) for j in range(6)]

        # Clamp max step to 2 deg
        max_dq = max(abs(v) for v in JTe) or 1.0
        alpha = min(0.5, 2.0 / max_dq)
        for j in range(6):
            q[j] += alpha * JTe[j]

    # Final check — accept if position is within 5mm
    tcp_fin = fk_fr20(q)
    if math.sqrt(sum((tcp_target[i] - tcp_fin[i]) ** 2 for i in range(3))) < 5.0:
        return q
    return None


def _mat4_mul(A, B):
    C = [[0.0]*4 for _ in range(4)]
    for i in range(4):
        for j in range(4):
            s = 0.0
            for k in range(4):
                s += A[i][k] * B[k][j]
            C[i][j] = s
    return C


def _mat4_trans_rpy(x, y, z, r, p, yaw):
    """Translation + RPY rotation as 4x4 transform.  RPY = Rz(yaw)*Ry(p)*Rx(r)."""
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        [cy*cp,  cy*sp*sr - sy*cr,  cy*sp*cr + sy*sr,  x],
        [sy*cp,  sy*sp*sr + cy*cr,  sy*sp*cr - cy*sr,  y],
        [-sp,    cp*sr,             cp*cr,              z],
        [0,      0,                 0,                  1],
    ]


def _mat4_rotz(a):
    c, s = math.cos(a), math.sin(a)
    return [[c,-s,0,0],[s,c,0,0],[0,0,1,0],[0,0,0,1]]


def _mat4_to_pos_rpy(T):
    """Extract (x,y,z) in m and (rx,ry,rz) in rad from 4x4 transform."""
    x, y, z = T[0][3], T[1][3], T[2][3]
    sy = math.sqrt(T[0][0]**2 + T[1][0]**2)
    if sy > 1e-6:
        rx = math.atan2(T[2][1], T[2][2])
        ry = math.atan2(-T[2][0], sy)
        rz = math.atan2(T[1][0], T[0][0])
    else:
        rx = math.atan2(-T[1][2], T[1][1])
        ry = math.atan2(-T[2][0], sy)
        rz = 0.0
    return x, y, z, rx, ry, rz


def fk_fr20(joints_deg):
    """Forward kinematics: 6 joint angles (deg) -> [x_mm, y_mm, z_mm, rx_deg, ry_deg, rz_deg]."""
    T = [[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]]
    for i, (xyz, rpy, _axis) in enumerate(_FK_CHAIN):
        T_origin = _mat4_trans_rpy(xyz[0], xyz[1], xyz[2], rpy[0], rpy[1], rpy[2])
        T = _mat4_mul(T, T_origin)
        q = joints_deg[i] * math.pi / 180.0
        T = _mat4_mul(T, _mat4_rotz(q))
    x, y, z, rx, ry, rz = _mat4_to_pos_rpy(T)
    return [x * 1000, y * 1000, z * 1000,
            rx * 180 / math.pi, ry * 180 / math.pi, rz * 180 / math.pi]


# ═══════════════════════════════════════════════════════════════
#  SimRobot — 로봇 없이 오프라인 시뮬레이션
# ═══════════════════════════════════════════════════════════════

class SimRobot:
    """Mock FAIRINO robot for offline testing.  MoveJ/MoveL block while
    interpolating, updating internal state at ~50 Hz so the telemetry
    loop and 3D viewer see smooth motion."""

    def __init__(self):
        self._joints = list(HOME_DEG)
        self._tcp = fk_fr20(self._joints)
        self._abort = False

    # ── state queries ────────────────────────────────────────
    def GetActualJointPosDegree(self):
        return 0, list(self._joints)

    def GetActualTCPPose(self):
        return 0, list(self._tcp)

    def GetForwardKin(self, joints):
        return 0, fk_fr20(joints)

    # ── motion commands ──────────────────────────────────────
    def MoveJ(self, joint_pos, tool=0, user=0, desc_pos=None,
              vel=20.0, acc=0.0, ovl=100.0, **kw):
        self._abort = False
        target = [float(v) for v in joint_pos]
        start = list(self._joints)
        max_delta = max(abs(target[i] - start[i]) for i in range(6))
        eff_speed = max(FR20_MAX_JOINT_VEL * (vel / 100.0) * (ovl / 100.0), 0.01)
        duration = max(max_delta / eff_speed, 0.05)
        dt = 0.02
        t = 0.0
        while t < duration:
            if self._abort:
                return -1
            alpha = min(t / duration, 1.0)
            for i in range(6):
                self._joints[i] = start[i] + (target[i] - start[i]) * alpha
            self._tcp = fk_fr20(self._joints)
            time.sleep(dt)
            t += dt
        self._joints = target
        self._tcp = fk_fr20(self._joints)
        return 0

    def MoveL(self, tcp_pos, tool=0, user=0, vel=20.0, acc=0.0, ovl=100.0, **kw):
        self._abort = False
        target = [float(v) for v in tcp_pos]
        start = list(self._tcp)
        dist = math.sqrt(sum((target[i] - start[i])**2 for i in range(3)))
        eff_speed = max(FR20_MAX_CART_VEL * (vel / 100.0) * (ovl / 100.0), 0.1)
        duration = max(dist / eff_speed, 0.05)
        dt = 0.02
        t = 0.0
        while t < duration:
            if self._abort:
                return -1
            alpha = min(t / duration, 1.0)
            for i in range(6):
                self._tcp[i] = start[i] + (target[i] - start[i]) * alpha
            time.sleep(dt)
            t += dt
        self._tcp = target
        return 0

    # ── safety / utility (no-op) ─────────────────────────────
    def SingularAvoidStart(self, **kw):
        return 0

    def SingularAvoidEnd(self):
        return 0

    def MoveGripper(self, *args, **kw):
        time.sleep(0.5)
        return 0

    def ImmStopJOG(self):
        self._abort = True
        return 0

    def StopMotion(self):
        self._abort = True
        return 0


class _SimStopProxy:
    """Stop proxy that calls SimRobot directly (no XML-RPC needed)."""
    def __init__(self, sim_robot):
        self._r = sim_robot

    def ImmStopJOG(self):
        self._r.ImmStopJOG()

    def StopMotion(self):
        self._r.StopMotion()


# ═══════════════════════════════════════════════════════════════
#  Main server
# ═══════════════════════════════════════════════════════════════

class FairinoWebUI:

    def __init__(self, sim_mode=False, mujoco_mode=False):
        self._sim_mode = sim_mode or mujoco_mode
        self._mujoco_mode = mujoco_mode

        if mujoco_mode:
            print("[SERVER] ★ MuJoCo SIMULATION — 물리 기반 PD제어 + CLIK")
            from mujoco_adapter import MuJoCoSimRobot
            self.robot = MuJoCoSimRobot()
            self._stop_proxy = _SimStopProxy(self.robot)
        elif sim_mode:
            print("[SERVER] ★ SIMPLE SIM — FK 기반 간이 시뮬")
            self.robot = SimRobot()
            self._stop_proxy = _SimStopProxy(self.robot)
        else:
            from fairino import Robot
            print(f"[SERVER] Connecting to robot at {ROBOT_IP} ...")
            self.robot = Robot.RPC(ROBOT_IP)
            Robot.RPC.is_connect = True  # CNDE 실패해도 XML-RPC 성공이면 강제 연결
            self.robot.RobotEnable(1)    # 로봇 서보 활성화
            print("[SERVER] RobotEnable(1) — 서보 ON")
            self._stop_proxy = xmlrpc.client.ServerProxy(
                f"http://{ROBOT_IP}:20003/RPC2", allow_none=True)

        # 캐시 상태
        if mujoco_mode:
            _, j = self.robot.GetActualJointPosDegree()
            _, t = self.robot.GetActualTCPPose()
            self._joints = [float(v) for v in j]
            self._tcp    = [float(v) for v in t]
        elif sim_mode:
            self._joints = list(HOME_DEG)
            self._tcp    = fk_fr20(HOME_DEG)
        else:
            self._joints = [0.0] * 6
            self._tcp    = [0.0] * 6
        self._motion_done = 1
        self._busy        = False
        self._seq_running = False
        self._seq_step    = -1
        self._seq_name    = ""
        self._stop_flag   = False
        self._msg         = "MuJoCo SIM" if mujoco_mode else ("SIM MODE" if sim_mode else "")
        self._logs        = []
        self._ik_preview  = None   # {"joints":[...], "tcp":[...]} or None

        # 자세 / 시퀀스
        self._poses: dict = {}
        self._sequences: dict = {}
        self._load_data()

        self._clients: set = set()

        # 소프트 리밋 조회
        if not sim_mode and not mujoco_mode:
            try:
                err, limits = self.robot.GetJointSoftLimitDeg(1)
                if err == 0 and limits:
                    # limits = [neg1,pos1,neg2,pos2,...,neg6,pos6]
                    print("[LIMITS] Joint soft limits (deg):")
                    for i in range(6):
                        lo, hi = limits[i*2], limits[i*2+1]
                        home_v = HOME_DEG[i]
                        flag = " *** OVER LIMIT ***" if (home_v < lo or home_v > hi) else ""
                        print(f"  J{i+1}: [{lo:.1f}, {hi:.1f}]  HOME={home_v:.1f}{flag}")
            except Exception as e:
                print(f"[LIMITS] Failed to read: {e}")

        # 상태 읽기 스레드
        threading.Thread(target=self._state_loop, daemon=True).start()
        print("[SERVER] Ready.")

    # ── 로그 ────────────────────────────────────────────────────
    def _log(self, msg: str):
        import datetime
        ts = datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3]
        entry = f"[{ts}] {msg}"
        self._logs.append(entry)
        if len(self._logs) > 50:
            self._logs = self._logs[-50:]
        print(entry)

    # ── 파일 I/O ──────────────────────────────────────────────
    def _load_data(self):
        if os.path.exists(POSES_FILE):
            try:
                with open(POSES_FILE) as f:
                    d = json.load(f)
                self._poses = d.get('poses', {})
                self._sequences = d.get('sequences', {})
                print(f"[DATA] Loaded {len(self._poses)} poses, {len(self._sequences)} sequences")
            except Exception as e:
                print(f"[DATA] Load error: {e}")

    def _save_data(self):
        with open(POSES_FILE, 'w') as f:
            json.dump({'poses': self._poses, 'sequences': self._sequences},
                      f, indent=2, ensure_ascii=False)

    # ── 상태 루프 (20 Hz) ─────────────────────────────────────
    def _state_loop(self):
        while True:
            try:
                e1, j = self.robot.GetActualJointPosDegree()
                e2, t = self.robot.GetActualTCPPose()
                if e1 == 0: self._joints = [float(v) for v in j]
                if e2 == 0: self._tcp    = [float(v) for v in t]
            except Exception:
                pass
            time.sleep(1.0 / TELEM_HZ)

    # ── 텔레메트리 ────────────────────────────────────────────
    def _telemetry(self) -> dict:
        d = {
            "type":        "telemetry",
            "joints":      [round(v, 3) for v in self._joints],
            "tcp":         [round(v, 3) for v in self._tcp],
            "busy":        self._busy,
            "seq_running": self._seq_running,
            "seq_step":    self._seq_step,
            "seq_name":    self._seq_name,
            "msg":         self._msg,
            "poses":       self._poses,
            "sequences":   self._sequences,
            "logs":        self._logs[-20:],
            "sim_mode":    self._sim_mode,
        }
        if self._ik_preview is not None:
            d["ik_preview"] = self._ik_preview
        return d

    # ── 명령 처리 ─────────────────────────────────────────────
    def _cmd(self, c: dict):
        action = c.get("action", "")

        if action == "stop":
            self._do_stop()

        elif action == "jog_joint":
            threading.Thread(target=self._do_jog_joint, daemon=True,
                             args=(c.get("axis", 0), c.get("sign", 1),
                                   c.get("step", 2.0), c.get("vel", 20),
                                   c.get("ovl", 100))).start()

        elif action == "jog_cart":
            threading.Thread(target=self._do_jog_cart, daemon=True,
                             args=(c.get("axis", 0), c.get("sign", 1),
                                   c.get("step", 5.0), c.get("vel", 20),
                                   c.get("ovl", 100))).start()

        elif action == "pose_save":
            name = c.get("name", "").strip()
            if name:
                self._poses[name] = {
                    "joints": [round(v, 3) for v in self._joints],
                    "tcp":    [round(v, 3) for v in self._tcp],
                }
                self._save_data()
                self._msg = f"Saved: {name}"

        elif action == "pose_save_direct":
            name = c.get("name", "").strip()
            joints = c.get("joints", [0]*6)
            tcp = c.get("tcp", [0]*6)
            if name:
                self._poses[name] = {
                    "joints": [round(float(v), 3) for v in joints],
                    "tcp":    [round(float(v), 3) for v in tcp],
                }
                self._save_data()

        elif action == "pose_go":
            name = c.get("name", "")
            target = c.get("target", "")
            if target == "real" and self._sim_mode:
                self._msg = "Cannot run REAL — server is in SIM mode"
                return
            if target == "sim" and not self._sim_mode:
                self._msg = "Cannot run SIM — server is in REAL mode"
                return
            if name in self._poses:
                threading.Thread(target=self._do_pose_go, daemon=True,
                                 args=(name, c.get("vel", 20),
                                       c.get("mode", "movej"),
                                       c.get("ovl", 100))).start()

        elif action == "pose_delete":
            name = c.get("name", "")
            if name in self._poses:
                del self._poses[name]
                self._save_data()
                self._msg = f"Deleted: {name}"

        elif action == "seq_save":
            name = c.get("name", "").strip()
            steps = c.get("steps", [])
            if name and steps:
                self._sequences[name] = {"steps": steps}
                self._save_data()
                self._msg = f"Seq saved: {name}"

        elif action == "seq_run":
            name = c.get("name", "")
            target = c.get("target", "")   # "sim" or "real"
            if target == "real" and self._sim_mode:
                self._msg = "Cannot run REAL — server is in SIM mode"
                return
            if target == "sim" and not self._sim_mode:
                self._msg = "Cannot run SIM — server is in REAL mode"
                return
            if name in self._sequences:
                threading.Thread(target=self._do_seq_run, daemon=True,
                                 args=(name, c.get("vel", 20),
                                       c.get("ovl", 100))).start()

        elif action == "seq_stop":
            self._do_stop()
            self._msg = "Seq stopped"

        elif action == "seq_delete":
            name = c.get("name", "")
            if name in self._sequences:
                del self._sequences[name]
                self._save_data()
                self._msg = f"Seq deleted: {name}"

        elif action == "gripper":
            threading.Thread(target=self._do_gripper, daemon=True,
                             args=(c.get("pos", 100), c.get("vel", 50),
                                   c.get("force", 50))).start()

        elif action == "ik_solve":
            tcp = c.get("tcp", [0] * 6)
            ref = c.get("ref_joints", None)
            self._do_ik_solve(tcp, ref)

        elif action == "ik_clear":
            self._ik_preview = None

    # ── IK Solve ──────────────────────────────────────────────
    def _do_ik_solve(self, tcp_target, ref_joints=None):
        tcp_target = [float(v) for v in tcp_target]
        if ref_joints is None:
            ref_joints = list(self._joints)
        else:
            ref_joints = [float(v) for v in ref_joints]
        try:
            if self._sim_mode:
                joints = ik_numeric(tcp_target, ref_joints)
                if joints is not None:
                    # FK verify
                    tcp_check = fk_fr20(joints)
                    err_mm = math.sqrt(sum((tcp_target[i] - tcp_check[i]) ** 2 for i in range(3)))
                    self._ik_preview = {
                        "joints": [round(v, 3) for v in joints],
                        "tcp":    [round(v, 3) for v in tcp_target],
                        "err_mm": round(err_mm, 2),
                    }
                    self._msg = f"IK OK (err={err_mm:.1f}mm)"
                    self._log(f"IK solve → {[round(v,1) for v in joints]}  err={err_mm:.1f}mm")
                else:
                    self._ik_preview = None
                    self._msg = "IK failed — no solution"
                    self._log("IK solve → FAILED (no convergence)")
            else:
                # Real robot SDK
                err, joints = self.robot.GetInverseKinRef(
                    0, desc_pos=tcp_target, joint_pos_ref=ref_joints)
                if err == 0:
                    self._ik_preview = {
                        "joints": [round(float(v), 3) for v in joints],
                        "tcp":    [round(v, 3) for v in tcp_target],
                        "err_mm": 0.0,
                    }
                    self._msg = "IK OK"
                    self._log(f"GetInverseKinRef → {[round(float(v),1) for v in joints]}")
                else:
                    self._ik_preview = None
                    self._msg = f"IK failed (err={err})"
                    self._log(f"GetInverseKinRef → err={err}")
        except Exception as e:
            self._ik_preview = None
            self._msg = f"IK err: {e}"
            self._log(f"IK solve exception: {e}")

    # ── STOP (별도 프록시 — lock 불필요) ──────────────────────
    def _do_stop(self):
        self._stop_flag = True
        self._seq_running = False
        self._msg = "STOP"
        self._log("StopMotion()")
        try:
            self._stop_proxy.StopMotion()
        except Exception:
            pass
        try:
            self._stop_proxy.ImmStopJOG()
        except Exception:
            pass
        # 에러 상태 클리어
        try:
            self.robot.ResetAllError()
            self._log("ResetAllError()")
        except Exception:
            pass
        self._busy = False

    # ── 속도 제한 ──────────────────────────────────────────────
    @staticmethod
    def _clamp_vel(vel):
        return min(float(vel), MAX_VEL)

    @staticmethod
    def _clamp_ovl(ovl):
        return max(1.0, min(float(ovl), 100.0))

    # ── Joint Jog ─────────────────────────────────────────────
    def _clear_and_ready(self):
        """모션 전 에러 클리어."""
        try:
            self.robot.ResetAllError()
        except Exception:
            pass

    def _do_jog_joint(self, axis, sign, step, vel, ovl=100):
        vel = self._clamp_vel(vel)
        ovl = self._clamp_ovl(ovl)
        if self._busy:
            return
        self._busy = True
        self._stop_flag = False
        try:
            self._clear_and_ready()
            err, joints = self.robot.GetActualJointPosDegree()
            if err != 0:
                self._msg = f"Read err: {err}"
                return
            target = [float(v) for v in joints]
            target[axis] += step * sign
            self._msg = f"J{axis+1} {'+'if sign>0 else ''}{step*sign:.1f} deg"
            tgt_str = [round(v, 2) for v in target]
            self._log(f"MoveJ({tgt_str}, tool=0, user=0, vel={vel}, ovl={ovl})")
            ret = self.robot.MoveJ(joint_pos=target, tool=0, user=0, vel=float(vel), ovl=float(ovl))
            self._log(f"MoveJ → ret={ret}")
            self._msg = "Done"
        except Exception as e:
            self._msg = f"Err: {e}"
        finally:
            self._busy = False

    # ── Cartesian Jog ─────────────────────────────────────────
    def _do_jog_cart(self, axis, sign, step, vel, ovl=100):
        vel = self._clamp_vel(vel)
        ovl = self._clamp_ovl(ovl)
        if self._busy:
            return
        self._busy = True
        self._stop_flag = False
        labels = ['X', 'Y', 'Z', 'Rx', 'Ry', 'Rz']
        unit = 'mm' if axis < 3 else 'deg'
        try:
            self._clear_and_ready()
            err, tcp = self.robot.GetActualTCPPose()
            e2, joints = self.robot.GetActualJointPosDegree()
            if err != 0:
                self._msg = f"Read err: {err}"
                return
            cur_j = [float(v) for v in joints] if e2 == 0 else [0.0]*6
            target = [float(v) for v in tcp]
            target[axis] += step * sign
            self._msg = f"{labels[axis]} {'+'if sign>0 else ''}{step*sign:.1f} {unit}"
            tgt_str = [round(v, 2) for v in target]
            self._log(f"SingularAvoidStart(protectMode=0, minShoulderPos=150, minElbowPos=50, minWristPos=20)")
            self._log(f"MoveL({tgt_str}, tool=0, user=0, vel={vel}, ovl={ovl})")
            self.robot.SingularAvoidStart(
                protectMode=0, minShoulderPos=150, minElbowPos=50, minWristPos=20)
            ret = self.robot.MoveL(desc_pos=target, tool=0, user=0, joint_pos=cur_j, vel=float(vel), ovl=float(ovl))
            self.robot.SingularAvoidEnd()
            self._log(f"MoveL → ret={ret}, SingularAvoidEnd()")
            self._msg = "Done"
        except Exception as e:
            self._msg = f"Err: {e}"
        finally:
            self._busy = False

    # ── Pose Go ───────────────────────────────────────────────
    def _do_pose_go(self, name, vel, mode, ovl=100):
        vel = self._clamp_vel(vel)
        ovl = self._clamp_ovl(ovl)
        if self._busy:
            return
        self._busy = True
        self._stop_flag = False
        try:
            self._clear_and_ready()
            pose = self._poses[name]
            jp = pose.get("joints", [0.0]*6)
            self._msg = f"Moving: {name}"
            if mode == "movel":
                self._log(f"SingularAvoidStart(protectMode=0, minShoulderPos=150, minElbowPos=50, minWristPos=20)")
                self._log(f"MoveL({pose['tcp']}, tool=0, user=0, vel={vel}, ovl={ovl})  # pose={name}")
                self.robot.SingularAvoidStart(
                    protectMode=0, minShoulderPos=150, minElbowPos=50, minWristPos=20)
                ret = self.robot.MoveL(desc_pos=pose["tcp"], tool=0, user=0, joint_pos=jp, vel=float(vel), ovl=float(ovl))
                self.robot.SingularAvoidEnd()
                self._log(f"MoveL → ret={ret}, SingularAvoidEnd()")
            else:
                self._log(f"MoveJ({pose['joints']}, tool=0, user=0, vel={vel}, ovl={ovl})  # pose={name}")
                ret = self.robot.MoveJ(joint_pos=jp, tool=0, user=0, vel=float(vel), ovl=float(ovl))
                self._log(f"MoveJ → ret={ret}")
            self._msg = f"Arrived: {name}"
        except Exception as e:
            self._msg = f"Err: {e}"
        finally:
            self._busy = False

    # ── Gripper ──────────────────────────────────────────────
    def _do_gripper(self, pos, vel, force):
        if self._busy:
            return
        self._busy = True
        try:
            self._log(f"MoveGripper(1, pos={pos}, vel={vel}, force={force})")
            ret = self.robot.MoveGripper(1, int(pos), int(vel), int(force),
                                         5000, 0, 0, 0, 0, 0)
            self._log(f"MoveGripper → {ret}")
            self._msg = f"Gripper pos={pos}"
        except Exception as e:
            self._msg = f"Gripper err: {e}"
        finally:
            self._busy = False

    # ── Sequence Run ──────────────────────────────────────────
    def _do_seq_run(self, name, vel, ovl=100):
        vel = self._clamp_vel(vel)
        ovl = self._clamp_ovl(ovl)
        if self._busy or self._seq_running:
            return
        self._busy = True
        self._seq_running = True
        self._seq_name = name
        self._stop_flag = False
        try:
            steps = self._sequences[name]["steps"]

            self._clear_and_ready()

            # ── HOME approach preamble ──
            self._msg = "Approaching HOME..."
            self._log(f"[seq:{name}] Preamble: MoveJ(HOME={HOME_DEG}, vel={APPROACH_VEL}, ovl={APPROACH_OVL})")
            ret = self.robot.MoveJ(joint_pos=HOME_DEG, tool=0, user=0,
                                   vel=float(APPROACH_VEL), ovl=float(APPROACH_OVL))
            self._log(f"[seq:{name}] HOME arrived, ret={ret}")
            if self._stop_flag:
                self._msg = "Seq stopped (during HOME approach)"
                return

            # HOME → 첫 번째 웨이포인트
            first_pose_joints = None
            for step in steps:
                if step.get("type") == "pose" and step.get("name") in self._poses:
                    first_pose_joints = self._poses[step["name"]]["joints"]
                    first_name = step["name"]
                    break
            if first_pose_joints:
                self._msg = f"Approaching first waypoint: {first_name}..."
                self._log(f"[seq:{name}] Preamble: MoveJ({first_pose_joints}, vel={APPROACH_VEL}, ovl={APPROACH_OVL})  # -> {first_name}")
                ret = self.robot.MoveJ(joint_pos=first_pose_joints, tool=0, user=0,
                                       vel=float(APPROACH_VEL), ovl=float(APPROACH_OVL))
                self._log(f"[seq:{name}] First waypoint arrived, ret={ret}")
                if self._stop_flag:
                    self._msg = "Seq stopped (during first waypoint approach)"
                    return

            # ── 시퀀스 실행 ──
            for i, step in enumerate(steps):
                if self._stop_flag:
                    self._msg = "Seq stopped"
                    break
                self._seq_step = i
                stype = step.get("type", "pose")

                if stype == "pose":
                    pname = step.get("name", "")
                    svel  = self._clamp_vel(step.get("vel", vel))
                    sovl  = self._clamp_ovl(step.get("ovl", ovl))
                    smode = step.get("mode", "movej")
                    if pname not in self._poses:
                        self._msg = f"Pose not found: {pname}"
                        break
                    pose = self._poses[pname]
                    self._msg = f"[{i+1}/{len(steps)}] -> {pname}"
                    if smode == "movel":
                        jp = pose.get("joints", [0.0]*6)
                        self._log(f"[seq:{name} {i+1}/{len(steps)}] SingularAvoidStart()")
                        self._log(f"[seq:{name} {i+1}/{len(steps)}] MoveL({pose['tcp']}, vel={svel}, ovl={sovl})  # {pname}")
                        self.robot.SingularAvoidStart(
                            protectMode=0, minShoulderPos=150, minElbowPos=50, minWristPos=20)
                        self.robot.MoveL(desc_pos=pose["tcp"], tool=0, user=0, joint_pos=jp, vel=float(svel), ovl=float(sovl))
                        self.robot.SingularAvoidEnd()
                        self._log(f"[seq:{name} {i+1}/{len(steps)}] MoveL done")
                    else:
                        self._log(f"[seq:{name} {i+1}/{len(steps)}] MoveJ({pose['joints']}, vel={svel}, ovl={sovl})  # {pname}")
                        self.robot.MoveJ(joint_pos=pose["joints"], tool=0, user=0, vel=float(svel), ovl=float(sovl))
                        self._log(f"[seq:{name} {i+1}/{len(steps)}] MoveJ done")

                elif stype == "move":
                    axis = step.get("axis", 2)
                    dist = step.get("dist", 10.0)
                    svel = self._clamp_vel(step.get("vel", vel))
                    sovl = self._clamp_ovl(step.get("ovl", ovl))
                    labels = ['X', 'Y', 'Z', 'Rx', 'Ry', 'Rz']
                    unit = 'mm' if axis < 3 else 'deg'
                    self._msg = (f"[{i+1}/{len(steps)}] "
                                 f"{labels[axis]} {'+' if dist > 0 else ''}{dist}{unit}")
                    err, tcp = self.robot.GetActualTCPPose()
                    e2, cur_j = self.robot.GetActualJointPosDegree()
                    if err != 0:
                        self._msg = f"Read err: {err}"
                        break
                    cur_jp = [float(v) for v in cur_j] if e2 == 0 else [0.0]*6
                    target = [float(v) for v in tcp]
                    target[axis] += dist
                    tgt_str = [round(v, 2) for v in target]
                    self._log(f"[seq:{name} {i+1}/{len(steps)}] SingularAvoidStart()")
                    self._log(f"[seq:{name} {i+1}/{len(steps)}] MoveL({tgt_str}, vel={svel}, ovl={sovl})  # {labels[axis]}{'+' if dist>0 else ''}{dist}{unit}")
                    self.robot.SingularAvoidStart(
                        protectMode=0, minShoulderPos=150, minElbowPos=50, minWristPos=20)
                    self.robot.MoveL(desc_pos=target, tool=0, user=0, joint_pos=cur_jp, vel=float(svel), ovl=float(sovl))
                    self.robot.SingularAvoidEnd()
                    self._log(f"[seq:{name} {i+1}/{len(steps)}] MoveL done")

                elif stype == "gripper":
                    pos   = step.get("pos", 100)
                    gvel  = step.get("vel", 50)
                    force = step.get("force", 50)
                    self._msg = f"[{i+1}/{len(steps)}] Gripper pos={pos}"
                    self._log(f"[seq:{name} {i+1}/{len(steps)}] MoveGripper(1, pos={pos}, vel={gvel}, force={force})")
                    self.robot.MoveGripper(1, int(pos), int(gvel), int(force),
                                           5000, 0, 0, 0, 0, 0)
                    self._log(f"[seq:{name} {i+1}/{len(steps)}] MoveGripper done")
                    time.sleep(1.5)  # 그리퍼 동작 대기

                elif stype == "wait":
                    sec = step.get("sec", 1.0)
                    self._msg = f"[{i+1}/{len(steps)}] Wait {sec}s"
                    t0 = time.time()
                    while time.time() - t0 < sec:
                        if self._stop_flag:
                            break
                        time.sleep(0.1)
            else:
                self._msg = f"Seq done: {name}"
        except Exception as e:
            self._msg = f"Seq err: {e}"
        finally:
            self._seq_running = False
            self._seq_step = -1
            self._seq_name = ""
            self._busy = False

    # ── WebSocket ─────────────────────────────────────────────
    async def _broadcast(self, msg: str):
        dead = set()
        for ws in list(self._clients):
            try:
                await ws.send(msg)
            except Exception:
                dead.add(ws)
        self._clients -= dead

    async def _telem_loop(self):
        while True:
            if self._clients:
                try:
                    await self._broadcast(json.dumps(self._telemetry()))
                except Exception:
                    pass
            await asyncio.sleep(1.0 / TELEM_HZ)

    async def _handle(self, ws):
        self._clients.add(ws)
        print(f"[WS] +client ({len(self._clients)})")
        loop = asyncio.get_running_loop()
        try:
            async for raw in ws:
                try:
                    await loop.run_in_executor(None, self._cmd, json.loads(raw))
                except Exception as e:
                    print(f"[WS] bad cmd: {e}")
        finally:
            self._clients.discard(ws)
            print(f"[WS] -client ({len(self._clients)})")

    async def _ws_serve(self):
        async with websockets.serve(self._handle, "0.0.0.0", WS_PORT,
                                    ping_interval=20, ping_timeout=60):
            print(f"[WS] ws://0.0.0.0:{WS_PORT}")
            await self._telem_loop()

    # ── HTTP ──────────────────────────────────────────────────
    def _run_http(self):
        web_dir = os.path.dirname(os.path.abspath(__file__))

        class Handler(http.server.SimpleHTTPRequestHandler):
            def __init__(self, *a, **kw):
                super().__init__(*a, directory=web_dir, **kw)
            def log_message(self, *a):
                pass

        with http.server.ThreadingHTTPServer(("0.0.0.0", HTTP_PORT), Handler) as srv:
            try:
                import subprocess
                out = subprocess.run(["ip", "-4", "-br", "addr"],
                                     capture_output=True, text=True).stdout
                print("=" * 50)
                mode_str = " [MuJoCo]" if self._mujoco_mode else (" [SIM]" if self._sim_mode else "")
                print(f"  FAIRINO Web UI{mode_str}:")
                for line in out.splitlines():
                    parts = line.split()
                    if len(parts) >= 3 and parts[1] == "UP":
                        ip = parts[2].split("/")[0]
                        if not parts[0].startswith(("lo", "docker")):
                            print(f"    http://{ip}:{HTTP_PORT}")
                print("=" * 50)
            except Exception:
                print(f"[HTTP] http://0.0.0.0:{HTTP_PORT}")
            srv.serve_forever()

    # ── Start ─────────────────────────────────────────────────
    def start(self):
        threading.Thread(target=self._run_http, daemon=True).start()
        asyncio.run(self._ws_serve())


if __name__ == "__main__":
    sim = "--sim" in sys.argv
    mj = "--mujoco" in sys.argv
    FairinoWebUI(sim_mode=sim, mujoco_mode=mj).start()
