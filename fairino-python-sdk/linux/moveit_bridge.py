#!/usr/bin/env python3
"""
MoveIt2 Bridge Server — Docker 내부 실행 (fake hardware 모드)

순수 rclpy + MoveGroup action / compute_cartesian_path 서비스 사용.
경로 계획 중 실시간 progress 스트리밍 지원.

Protocol (JSON over TCP:9999):
  요청:
    {"cmd": "ping"}
    {"cmd": "plan",
     "current_joints": [j1..j6],        # deg
     "goal_joints":    [j1..j6]}         # deg
    {"cmd": "plan_cartesian",
     "current_joints": [j1..j6],         # deg
     "start_pose": [x,y,z,rx,ry,rz],    # mm, deg
     "end_pose":   [x,y,z,rx,ry,rz],    # mm, deg
     "max_step_mm": 1.0}
    {"cmd": "stop"}
  응답 (여러 줄 스트리밍):
    {"status": "progress", "msg": "..."}   # 0개 이상, 중간 로그
    {"status": "ok", ...}                  # 최종 성공
    {"status": "error", "msg": "..."}      # 최종 실패
"""

import json
import math
import socket
import threading
import time
import traceback

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint
from moveit_msgs.srv import GetCartesianPath
from geometry_msgs.msg import Pose, Point, Quaternion
from sensor_msgs.msg import JointState

# ──────────────────────────────────────────────────────────────────────────────
MOVE_GROUP_NAME = 'fairino3_v6_group'
JOINT_NAMES     = ['j1', 'j2', 'j3', 'j4', 'j5', 'j6']
BRIDGE_PORT     = 9999
PLAN_TIMEOUT    = 30.0   # s

# ⚠ URDF 확인: ros2 topic echo /robot_description | grep '<link name'
PLANNING_FRAME  = 'base_link'
EEF_LINK        = 'wrist3_link'   # FR3 tip_link (SRDF 확인 완료)
# ──────────────────────────────────────────────────────────────────────────────


def _euler_zyx_to_quat(rx_deg, ry_deg, rz_deg):
    """FAIRINO Euler (Rx,Ry,Rz deg, ZYX) → quaternion (x,y,z,w)"""
    rx, ry, rz = math.radians(rx_deg), math.radians(ry_deg), math.radians(rz_deg)
    cx, cy, cz = math.cos(rx/2), math.cos(ry/2), math.cos(rz/2)
    sx, sy, sz = math.sin(rx/2), math.sin(ry/2), math.sin(rz/2)
    return (sx*cy*cz - cx*sy*sz,   # x
            cx*sy*cz + sx*cy*sz,   # y
            cx*cy*sz - sx*sy*cz,   # z
            cx*cy*cz + sx*sy*sz)   # w


def _pose_from_fairino(xyzrxryrz):
    x, y, z, rx, ry, rz = xyzrxryrz
    qx, qy, qz, qw = _euler_zyx_to_quat(rx, ry, rz)
    p = Pose()
    p.position    = Point(x=x/1000.0, y=y/1000.0, z=z/1000.0)
    p.orientation = Quaternion(x=qx, y=qy, z=qz, w=qw)
    return p


class MoveItBridgeNode(Node):
    def __init__(self):
        super().__init__('moveit_bridge')
        self.get_logger().info('MoveIt2 Bridge 초기화...')

        self._move_client = ActionClient(self, MoveGroup, '/move_action')
        self.get_logger().info('MoveGroup action server 대기 중 (최대 90s)...')
        if not self._move_client.wait_for_server(timeout_sec=90.0):
            raise RuntimeError('MoveGroup action server 연결 실패')
        self.get_logger().info('MoveGroup 연결 완료')

        self._cart_client = self.create_client(GetCartesianPath, '/compute_cartesian_path')
        self.get_logger().info('compute_cartesian_path 서비스 대기 중...')
        if not self._cart_client.wait_for_service(timeout_sec=30.0):
            self.get_logger().warn('/compute_cartesian_path 서비스 없음')
        else:
            self.get_logger().info('Cartesian 서비스 연결 완료')

    # ── Joint-space 경로 계획 ─────────────────────────────────────────────────
    def plan_trajectory(self, current_deg, goal_deg, progress=None):
        """
        OMPL joint-space 경로 계획.
        progress(str) 콜백으로 중간 상태 스트리밍.
        반환: (ok, waypoints[N][6] deg, msg)
        """
        def prog(msg):
            self.get_logger().info(msg)
            if progress:
                progress(msg)

        current_rad = [math.radians(d) for d in current_deg]
        goal_rad    = [math.radians(d) for d in goal_deg]

        prog(f'[plan] 시작 관절: {[round(d,1) for d in current_deg]}')
        prog(f'[plan] 목표 관절: {[round(d,1) for d in goal_deg]}')
        prog('[plan] MoveGroup goal 전송 중...')

        goal_msg = MoveGroup.Goal()
        req = goal_msg.request
        req.group_name                      = MOVE_GROUP_NAME
        req.num_planning_attempts           = 10
        req.allowed_planning_time           = PLAN_TIMEOUT - 5.0
        req.max_velocity_scaling_factor     = 0.3
        req.max_acceleration_scaling_factor = 0.3
        req.workspace_parameters.header.frame_id = PLANNING_FRAME
        req.workspace_parameters.min_corner.x = -2.0
        req.workspace_parameters.min_corner.y = -2.0
        req.workspace_parameters.min_corner.z = -2.0
        req.workspace_parameters.max_corner.x =  2.0
        req.workspace_parameters.max_corner.y =  2.0
        req.workspace_parameters.max_corner.z =  2.0

        js = JointState()
        js.name     = list(JOINT_NAMES)
        js.position = list(current_rad)
        req.start_state.joint_state = js
        req.start_state.is_diff = False

        c = Constraints()
        for name, val in zip(JOINT_NAMES, goal_rad):
            jc = JointConstraint()
            jc.joint_name = name; jc.position = val
            jc.tolerance_above = 0.001; jc.tolerance_below = 0.001
            jc.weight = 1.0
            c.joint_constraints.append(jc)
        req.goal_constraints = [c]
        goal_msg.planning_options.plan_only = True
        goal_msg.planning_options.replan    = False

        # MoveGroup action 피드백 → progress 스트리밍
        last_state = [None]
        def feedback_cb(fb_msg):
            state = getattr(fb_msg.feedback, 'state', None)
            if state and state != last_state[0]:
                prog(f'[OMPL] 상태: {state}')
                last_state[0] = state

        t0 = time.time()
        ok, wps, msg = self._send_move_goal(goal_msg, feedback_cb, prog)
        prog(f'[plan] 완료 ({time.time()-t0:.1f}s): {msg}')
        return ok, wps, msg

    # ── Cartesian 직선 경로 계획 ──────────────────────────────────────────────
    def plan_cartesian(self, current_deg, start_pose, end_pose,
                       max_step_mm=1.0, progress=None):
        """
        TCP 직선 경로 IK 계산 (compute_cartesian_path).
        반환: (ok, waypoints[N][6] deg, fraction 0‒1, msg)
        """
        def prog(msg):
            self.get_logger().info(msg)
            if progress:
                progress(msg)

        if not self._cart_client.service_is_ready():
            return False, [], 0.0, '/compute_cartesian_path 서비스 미연결'

        current_rad = [math.radians(d) for d in current_deg]
        dist_mm = math.sqrt(sum((end_pose[i]-start_pose[i])**2 for i in range(3)))
        n_pts   = int(dist_mm / max_step_mm) + 2
        prog(f'[cartesian] 거리: {dist_mm:.1f}mm, step: {max_step_mm}mm, 예상 경유점: ~{n_pts}개')
        prog(f'[cartesian] 시작: {[round(v,1) for v in start_pose[:3]]}mm')
        prog(f'[cartesian] 끝:   {[round(v,1) for v in end_pose[:3]]}mm')
        prog(f'[cartesian] EEF 링크: {EEF_LINK}, 프레임: {PLANNING_FRAME}')
        prog('[cartesian] IK 연산 시작...')

        req = GetCartesianPath.Request()
        req.header.frame_id  = PLANNING_FRAME
        req.group_name       = MOVE_GROUP_NAME
        req.link_name        = EEF_LINK
        req.max_step         = max_step_mm / 1000.0
        req.jump_threshold   = 0.0
        req.avoid_collisions = True
        req.path_constraints = Constraints()

        js = JointState()
        js.name     = list(JOINT_NAMES)
        js.position = list(current_rad)
        req.start_state.joint_state = js
        req.start_state.is_diff = False
        req.waypoints = [_pose_from_fairino(start_pose), _pose_from_fairino(end_pose)]

        # elapsed timer (서비스는 피드백 없음 → 시간으로 표시)
        stop_timer = threading.Event()
        t0 = time.time()
        def _timer():
            while not stop_timer.wait(timeout=1.0):
                prog(f'[cartesian] IK 계산 중... {time.time()-t0:.1f}s 경과')
        threading.Thread(target=_timer, daemon=True).start()

        event = threading.Event()
        box   = {}
        def on_done(future):
            try:   box['value'] = future.result()
            except Exception as e: box['error'] = str(e)
            event.set()

        self._cart_client.call_async(req).add_done_callback(on_done)
        timed_out = not event.wait(timeout=PLAN_TIMEOUT)
        stop_timer.set()

        if timed_out:
            return False, [], 0.0, f'IK 연산 시간 초과 ({PLAN_TIMEOUT}s)'
        if 'error' in box:
            return False, [], 0.0, box['error']

        resp     = box['value']
        fraction = resp.fraction
        elapsed  = time.time() - t0
        prog(f'[cartesian] IK 완료: {elapsed:.1f}s, fraction={fraction*100:.1f}%')

        if fraction < 0.99:
            return False, [], fraction, (
                f'직선 경로 {fraction*100:.1f}% 만 계획 가능 '
                '(특이점·관절한계·충돌). 시작/끝점을 조정하세요.')

        traj = resp.solution.joint_trajectory
        if not traj.points:
            return False, [], fraction, 'trajectory 비어있음'

        waypoints = [[math.degrees(r) for r in pt.positions] for pt in traj.points]
        prog(f'[cartesian] {len(waypoints)} waypoints 생성 완료')
        return True, waypoints, fraction, f'직선 계획 완료: {len(waypoints)} waypoints'

    # ── 공통: MoveGroup goal 전송 ─────────────────────────────────────────────
    def _send_move_goal(self, goal_msg, feedback_cb=None, prog=None):
        event = threading.Event()
        box   = {}

        # elapsed timer
        stop_timer = threading.Event()
        t0 = time.time()
        def _timer():
            while not stop_timer.wait(timeout=1.0):
                if prog:
                    prog(f'[OMPL] 계획 중... {time.time()-t0:.1f}s 경과')
        threading.Thread(target=_timer, daemon=True).start()

        def on_result(future):
            try:   box['value'] = future.result()
            except Exception as e: box['error'] = str(e)
            event.set()

        def on_accepted(future):
            try:
                gh = future.result()
                if not gh.accepted:
                    box['error'] = 'move_group이 Goal을 거부함'
                    event.set()
                    return
                if prog: prog('[OMPL] Goal 수락됨. 경로 계획 실행 중...')
                gh.get_result_async().add_done_callback(on_result)
            except Exception as e:
                box['error'] = str(e)
                event.set()

        self._move_client.send_goal_async(
            goal_msg,
            feedback_callback=feedback_cb,
        ).add_done_callback(on_accepted)

        timed_out = not event.wait(timeout=PLAN_TIMEOUT)
        stop_timer.set()

        if timed_out:
            return False, [], f'계획 시간 초과 ({PLAN_TIMEOUT}s)'
        if 'error' in box:
            return False, [], box['error']

        result = box['value'].result
        if result.error_code.val != 1:
            code = result.error_code.val
            CODES = {
                -1:'FAILURE', -2:'PLANNING_FAILED', -3:'INVALID_MOTION_PLAN',
                -10:'START_STATE_IN_COLLISION', -12:'GOAL_IN_COLLISION',
                -14:'GOAL_CONSTRAINTS_VIOLATED', -15:'INVALID_GROUP_NAME',
            }
            return False, [], f'계획 실패: {CODES.get(code, f"code={code}")}'

        traj = result.planned_trajectory.joint_trajectory
        if not traj.points:
            return False, [], '계획 성공이나 trajectory 비어있음'

        wps = [[math.degrees(r) for r in pt.positions] for pt in traj.points]
        return True, wps, f'{len(wps)} waypoints'


# ── TCP 클라이언트 핸들러 ────────────────────────────────────────────────────
def handle_client(conn: socket.socket, node: MoveItBridgeNode, addr):
    node.get_logger().info(f'클라이언트 연결: {addr}')

    def send_json(obj):
        try:
            conn.sendall((json.dumps(obj, ensure_ascii=False) + '\n').encode())
        except Exception:
            pass

    def send_progress(msg: str):
        send_json({'status': 'progress', 'msg': msg})

    try:
        data = b''
        while True:
            chunk = conn.recv(4096)
            if not chunk:
                break
            data += chunk
            try:
                req = json.loads(data.decode())
                data = b''
            except json.JSONDecodeError:
                continue

            cmd = req.get('cmd', '')
            node.get_logger().info(f'요청: cmd={cmd}')

            if cmd == 'ping':
                send_json({'status': 'ok'})

            elif cmd == 'plan':
                current = req.get('current_joints')
                goal    = req.get('goal_joints')
                if not current or not goal or len(current) != 6 or len(goal) != 6:
                    send_json({'status': 'error',
                               'msg': 'current_joints / goal_joints 누락 또는 길이 오류'})
                else:
                    try:
                        ok, wps, msg = node.plan_trajectory(current, goal, send_progress)
                        send_json({'status': 'ok', 'waypoints': wps,
                                   'count': len(wps), 'msg': msg}
                                  if ok else {'status': 'error', 'msg': msg})
                    except Exception as e:
                        traceback.print_exc()
                        send_json({'status': 'error', 'msg': str(e)})

            elif cmd == 'plan_cartesian':
                current    = req.get('current_joints')
                start_pose = req.get('start_pose')
                end_pose   = req.get('end_pose')
                max_step   = float(req.get('max_step_mm', 1.0))
                if (not current or not start_pose or not end_pose
                        or len(current) != 6
                        or len(start_pose) != 6 or len(end_pose) != 6):
                    send_json({'status': 'error',
                               'msg': 'current_joints / start_pose / end_pose 누락'})
                else:
                    try:
                        ok, wps, frac, msg = node.plan_cartesian(
                            current, start_pose, end_pose, max_step, send_progress)
                        send_json({'status': 'ok', 'waypoints': wps,
                                   'count': len(wps), 'fraction': frac, 'msg': msg}
                                  if ok else
                                  {'status': 'error', 'fraction': frac, 'msg': msg})
                    except Exception as e:
                        traceback.print_exc()
                        send_json({'status': 'error', 'msg': str(e)})

            elif cmd == 'stop':
                send_json({'status': 'ok'})

            else:
                send_json({'status': 'error', 'msg': f'알 수 없는 cmd: {cmd}'})

    except Exception as e:
        node.get_logger().error(f'클라이언트 처리 오류: {e}')
    finally:
        conn.close()
        node.get_logger().info(f'클라이언트 종료: {addr}')


def main():
    rclpy.init()
    node = MoveItBridgeNode()

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(('0.0.0.0', BRIDGE_PORT))
    server.listen(5)
    node.get_logger().info(f'Bridge 서버 시작 — 포트 {BRIDGE_PORT}')

    try:
        while True:
            conn, addr = server.accept()
            threading.Thread(
                target=handle_client, args=(conn, node, addr), daemon=True).start()
    except KeyboardInterrupt:
        pass
    finally:
        server.close()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
