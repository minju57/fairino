import sys
import os
import json
import math
import socket
import time
import threading
import numpy as np
import h5py

from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QTabWidget,
    QGroupBox, QTableWidget, QTableWidgetItem, QLabel,
    QPushButton, QSlider, QVBoxLayout, QHBoxLayout, QGridLayout,
    QHeaderView, QSizePolicy, QLineEdit, QProgressBar, QPlainTextEdit,
    QFileDialog,
)
from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QFont, QColor
import pyqtgraph as pg

from fairino import Robot
from spacemouse_control import SpaceMouse, SpaceMouseController


# ── MoveIt2 Bridge 클라이언트 ────────────────────────────────
class MoveItClient:
    """
    moveit_bridge.py (Docker)와 TCP 소켓으로 통신.
    Docker가 실행 중이지 않으면 None 반환, 예외 없이 graceful degrade.
    """
    BRIDGE_HOST = '127.0.0.1'
    BRIDGE_PORT = 9999
    TIMEOUT     = 15.0   # 경로 계획 + 실행 포함

    @classmethod
    def _request(cls, payload: dict, progress_cb=None) -> dict:
        """
        브릿지에 요청. progress_cb(str)이 있으면 중간 progress 메시지를 콜백으로 전달.
        최종 응답(status=ok|error)을 반환.
        """
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
                s.settimeout(cls.TIMEOUT)
                s.connect((cls.BRIDGE_HOST, cls.BRIDGE_PORT))
                s.sendall((json.dumps(payload) + '\n').encode())
                buf = ''
                while True:
                    chunk = s.recv(4096)
                    if not chunk:
                        break
                    buf += chunk.decode('utf-8', errors='replace')
                    while '\n' in buf:
                        line, buf = buf.split('\n', 1)
                        line = line.strip()
                        if not line:
                            continue
                        try:
                            r = json.loads(line)
                        except json.JSONDecodeError:
                            continue
                        if r.get('status') == 'progress':
                            if progress_cb:
                                progress_cb(r.get('msg', ''))
                        else:
                            return r
        except Exception as e:
            return {'status': 'error', 'msg': f'Bridge 연결 실패: {e}'}

    @classmethod
    def ping(cls) -> bool:
        r = cls._request({'cmd': 'ping'})
        return r.get('status') == 'ok'

    @classmethod
    def plan(cls, current_joints_deg: list, goal_joints_deg: list) -> tuple:
        """
        충돌 회피 경로 계획 (fake hardware — XML-RPC 충돌 없음).
        반환: (ok: bool, waypoints: list[list[float]], msg: str)
          waypoints: 각 경유점의 관절 각도 (deg), 형태 N×6
        """
        r = cls._request({
            'cmd': 'plan',
            'current_joints': current_joints_deg,
            'goal_joints':    goal_joints_deg,
        })
        ok       = r.get('status') == 'ok'
        waypoints = r.get('waypoints', [])
        msg      = r.get('msg', '')
        return ok, waypoints, msg

    @classmethod
    def plan_cartesian(cls, current_joints_deg: list,
                       start_pose: list, end_pose: list,
                       max_step_mm: float = 1.0,
                       progress_cb=None) -> tuple:
        """
        TCP 직선 경로 계획 (용접).
        start_pose / end_pose: [X(mm),Y(mm),Z(mm),Rx,Ry,Rz(deg)]
        반환: (ok, waypoints, fraction, msg)
        """
        r = cls._request({
            'cmd':            'plan_cartesian',
            'current_joints': current_joints_deg,
            'start_pose':     start_pose,
            'end_pose':       end_pose,
            'max_step_mm':    max_step_mm,
        }, progress_cb=progress_cb)
        ok        = r.get('status') == 'ok'
        waypoints = r.get('waypoints', [])
        fraction  = r.get('fraction', 0.0)
        msg       = r.get('msg', '')
        return ok, waypoints, fraction, msg

    @classmethod
    def stop(cls):
        cls._request({'cmd': 'stop'})

# ─────────────────────────────────────────────
ROBOT_IP   = '192.168.58.2'
STATE_HZ   = 20       # 상태 읽기 주기 (Hz)
JOG_STEP   = 2.0      # 관절 jog 스텝 (deg)
CART_STEP  = 5.0      # 카테시안 jog 스텝 (mm / deg)
PLOT_SECS  = 10.0     # 그래프 표시 시간 (s)
# ─────────────────────────────────────────────


class RobotWorker:
    """로봇 통신을 담당하는 백그라운드 워커."""

    def __init__(self):
        self.robot = Robot.RPC(ROBOT_IP)
        Robot.RPC.is_connect = True

        self.lock       = threading.Lock()   # 상태 변수 보호
        self.robot_lock = threading.Lock()   # xmlrpc 호출 직렬화 (스레드 안전)
        self._joints = [0.0] * 6
        self._pose   = [0.0] * 6
        self._speeds = [0.0] * 6
        self._estop  = 0
        self._motion_done = 1
        self._drag   = 0

        # jog 명령 큐 (None이면 대기)
        self._jog_cmd  = None     # ('joint'|'cart', axis_idx, sign) or None
        self._jog_vel  = 10       # %

        # 명령값 시각화용 (SpaceMouse + Cart Jog 공용)
        self._display_delta      = [0.0] * 6
        self._display_delta_time = 0.0
        self._display_lock       = threading.Lock()

        # SpaceMouse
        self.sm = SpaceMouse()
        self._sm_thread = threading.Thread(target=self.sm.run, daemon=True)
        self._sm_thread.start()
        self.sm_controller = SpaceMouseController(self.robot, self.robot_lock, self.sm)

        # Manipulability
        self._manip_yoshikawa = 0.0
        self._manip_sigmas    = [0.0] * 6
        self._manip_condition = float('inf')

        self._running = True
        self._state_thread = threading.Thread(target=self._state_loop, daemon=True)
        self._state_thread.start()
        self._manip_thread = threading.Thread(target=self._manip_loop, daemon=True)
        self._manip_thread.start()

    # ── 상태 ────────────────────────────────────
    @property
    def joints(self):
        with self.lock:
            return list(self._joints)

    @property
    def pose(self):
        with self.lock:
            return list(self._pose)

    @property
    def speeds(self):
        with self.lock:
            return list(self._speeds)

    @property
    def estop(self):
        with self.lock:
            return self._estop

    @property
    def manipulability(self):
        with self.lock:
            return self._manip_yoshikawa, list(self._manip_sigmas), self._manip_condition

    @property
    def motion_done(self):
        with self.lock:
            return self._motion_done

    # ── 상태 읽기 루프 ───────────────────────────
    def _state_loop(self):
        period = 1.0 / STATE_HZ
        while self._running:
            t0 = time.time()
            try:
                with self.robot_lock:
                    err, j  = self.robot.GetActualJointPosDegree()
                    err2, p = self.robot.GetActualTCPPose()
                    err3, s = self.robot.GetActualJointSpeedsDegree()
                    err4, es = self.robot.GetRobotEmergencyStopState()
                    err5, md = self.robot.GetRobotMotionDone()

                with self.lock:
                    if err  == 0: self._joints = list(j)
                    if err2 == 0: self._pose   = list(p)
                    if err3 == 0: self._speeds = list(s)
                    if err4 == 0: self._estop  = es
                    if err5 == 0: self._motion_done = md
            except Exception as e:
                print(f'[State] Error: {e}')

            elapsed = time.time() - t0
            time.sleep(max(0.0, period - elapsed))

    # ── Manipulability 계산 루프 (2 Hz) ─────────
    def _manip_loop(self):
        DQ_DEG = 0.5                        # 섭동 크기 (deg)
        DQ_RAD = DQ_DEG * math.pi / 180.0  # 섭동 (rad)
        D2R    = math.pi / 180.0
        period = 0.5
        while self._running:
            t0 = time.time()
            joints = self.joints
            with self.robot_lock:
                err0, p0 = self.robot.GetForwardKin(joints)
            if err0 != 0 or p0 is None:
                time.sleep(period)
                continue
            # 수치 Jacobian 6×6 — 단위 통일: 선속도 m/rad, 각속도 rad/rad
            # GetForwardKin 반환: [X(mm), Y(mm), Z(mm), Rx(deg), Ry(deg), Rz(deg)]
            J = np.zeros((6, 6))
            ok = True
            for i in range(6):
                q1 = list(joints)
                q1[i] += DQ_DEG
                with self.robot_lock:
                    err1, p1 = self.robot.GetForwardKin(q1)
                if err1 != 0 or p1 is None:
                    ok = False
                    break
                J[0, i] = (p1[0] - p0[0]) / 1000.0 / DQ_RAD  # X mm → m/rad
                J[1, i] = (p1[1] - p0[1]) / 1000.0 / DQ_RAD  # Y
                J[2, i] = (p1[2] - p0[2]) / 1000.0 / DQ_RAD  # Z
                J[3, i] = (p1[3] - p0[3]) * D2R    / DQ_RAD  # Rx deg → rad/rad
                J[4, i] = (p1[4] - p0[4]) * D2R    / DQ_RAD  # Ry
                J[5, i] = (p1[5] - p0[5]) * D2R    / DQ_RAD  # Rz
            if not ok:
                time.sleep(period)
                continue
            try:
                sigmas = np.linalg.svd(J, compute_uv=False)          # 내림차순
                w      = float(np.prod(sigmas))                        # Yoshikawa ≈ sqrt(det(JJᵀ))
                cond   = float(sigmas[0] / sigmas[-1]) if sigmas[-1] > 1e-9 else float('inf')
            except Exception:
                sigmas = np.zeros(6)
                w, cond = 0.0, float('inf')
            with self.lock:
                self._manip_yoshikawa = w
                self._manip_sigmas    = list(sigmas)
                self._manip_condition = cond
            elapsed = time.time() - t0
            time.sleep(max(0.0, period - elapsed))

    # ── 명령 ────────────────────────────────────
    def set_vel(self, vel):
        self._jog_vel = int(vel)
        self.sm_controller.set_vel_scale(vel / 10.0)  # 10 = 기본(1.0배)

    @property
    def display_delta(self) -> list:
        """시각화용 현재 명령 delta [X,Y,Z,Rx,Ry,Rz]."""
        if self.sm_controller.active:
            return self.sm_controller.current_delta
        with self._display_lock:
            if time.time() - self._display_delta_time < 0.4:
                return list(self._display_delta)
        return [0.0] * 6

    def _set_display_delta(self, delta: list):
        with self._display_lock:
            self._display_delta      = list(delta)
            self._display_delta_time = time.time()

    def _stop_sm(self):
        """SpaceMouse 서보 중단 (jog/stop 전에 항상 호출)."""
        self.sm_controller.set_active(False)

    def move_joint_step(self, axis, sign):
        """관절 한 스텝 이동."""
        self._stop_sm()
        joints = self.joints
        joints[axis] += sign * JOG_STEP
        with self.robot_lock:
            self.robot.MoveJ(joint_pos=joints, tool=0, user=0, vel=self._jog_vel)

    def move_cart_step(self, axis, sign):
        """카테시안 한 스텝 이동."""
        self._stop_sm()
        delta = [0.0] * 6
        delta[axis] = sign * CART_STEP
        self._set_display_delta(delta)
        target = [p + d for p, d in zip(self.pose, delta)]
        with self.robot_lock:
            self.robot.MoveCart(desc_pos=target, tool=0, user=0, vel=self._jog_vel)

    def stop(self):
        self._stop_sm()
        with self.robot_lock:
            self.robot.StopMotion()

    def estop_cmd(self):
        self._stop_sm()
        with self.robot_lock:
            self.robot.EmergencyStop()

    def enable(self, state: int):
        with self.robot_lock:
            self.robot.RobotEnable(state=state)

    def go_home(self):
        """0도 자세로 이동."""
        self._stop_sm()
        with self.robot_lock:
            self.robot.MoveJ(joint_pos=[0, 0, 0, 0, 0, 0], tool=0, user=0, vel=10)

    # ── Manipulability HOME ──────────────────────
    # 기본값 없음 — 반드시 사용자가 티칭 후 set_home_manip_joints() 호출해야 함
    _home_manip_joints = None  # list[float] | None

    def set_home_manip_joints(self, joints: list):
        """현재 관절 각도를 high-manipulability HOME으로 저장."""
        RobotWorker._home_manip_joints = list(joints)
        print(f'[HOME] Manip HOME 저장: {[round(j,2) for j in joints]}')

    def go_home_manip(self) -> str:
        """
        저장된 high-manipulability 자세로 저속(vel=8%) MoveJ 이동.
        FAIRINO가 내부적으로 충돌 없는 joint trajectory를 생성함.
        반환값: 'ok' | 에러 메시지 문자열
        """
        if RobotWorker._home_manip_joints is None:
            msg = '[HOME] Manip HOME이 설정되지 않았습니다. 먼저 원하는 자세에서 "Set Current as HOME"을 누르세요.'
            print(msg)
            return msg

        self._stop_sm()
        target = list(RobotWorker._home_manip_joints)
        print(f'[HOME] Manip HOME으로 이동: {[round(j,2) for j in target]}')
        with self.robot_lock:
            err = self.robot.MoveJ(joint_pos=target, tool=0, user=0, vel=8)
        if err != 0:
            msg = f'[HOME] MoveJ 실패 (err={err})'
            print(msg)
            return msg
        return 'ok'

    def _wait_motion_done(self, timeout=30):
        """motion 완료 대기. _state_loop 캐시값(20Hz) 사용."""
        time.sleep(0.15)   # 명령 전달 대기
        t0 = time.time()
        while time.time() - t0 < timeout:
            if self.motion_done:
                return
            time.sleep(0.05)

    def shutdown(self):
        self._stop_sm()
        self.sm_controller.shutdown()
        self.sm.stop()
        self._running = False


# ─────────────────────────────────────────────
class MainWindow(QMainWindow):

    # 스레드 → GUI 스레드 안전 통신용 시그널
    _weld_log_signal  = pyqtSignal(str)
    _weld_done_signal = pyqtSignal()
    _rec_status_signal = pyqtSignal(str)   # RECORD 탭 상태 텍스트

    def __init__(self, worker: RobotWorker):
        super().__init__()
        self.worker = worker
        self.setWindowTitle('FAIRINO Robot Console')
        self.resize(1000, 700)

        font = QFont('Arial', 9)
        self.setFont(font)

        self._weld_busy = False   # 스레드 실행 중 플래그 (bool 대입은 GIL 덕에 thread-safe)

        # ── RECORD 탭 상태 ────────────────────────────────────────────────────
        self._rec_running  = False          # 기록 중 플래그
        self._rec_data     = []             # list of dicts (각 샘플)
        self._rec_thread   = None
        self._rec_save_dir = os.path.expanduser('~/fairino_records')

        tabs = QTabWidget()
        tabs.addTab(self._make_robot_tab(),        'ROBOT')
        tabs.addTab(self._make_control_plot_tab(), 'CONTROL')
        tabs.addTab(self._make_weld_tab(),         'WELD LINE')
        tabs.addTab(self._make_record_tab(),       'RECORD')
        self.setCentralWidget(tabs)

        # 상태 갱신 타이머
        self._timer = QTimer()
        self._timer.timeout.connect(self._update_display)
        self._timer.start(int(1000 / STATE_HZ))

        # 플롯 데이터
        self._plot_time  = []
        self._plot_joints = [[] for _ in range(6)]
        self._t0 = time.time()

    # ── ROBOT 탭 ─────────────────────────────────
    def _make_robot_tab(self):
        w = QWidget()
        layout = QVBoxLayout(w)

        # 상태 표시
        status_grp = QGroupBox('Status')
        s_layout = QHBoxLayout(status_grp)
        self._lbl_estop  = self._status_label('E-STOP: -', 'gray')
        self._lbl_motion = self._status_label('Motion: -', 'gray')
        self._lbl_ip     = QLabel(f'IP: {ROBOT_IP}')
        s_layout.addWidget(self._lbl_ip)
        s_layout.addWidget(self._lbl_estop)
        s_layout.addWidget(self._lbl_motion)
        s_layout.addStretch()
        layout.addWidget(status_grp)

        # 관절 테이블
        joint_grp = QGroupBox('Joint State')
        j_layout = QVBoxLayout(joint_grp)
        self._joint_table = QTableWidget(6, 3)
        self._joint_table.setHorizontalHeaderLabels(['Joint', 'Angle (deg)', 'Speed (deg/s)'])
        self._joint_table.verticalHeader().setVisible(False)
        self._joint_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self._joint_table.setFixedHeight(200)
        for i in range(6):
            self._joint_table.setItem(i, 0, QTableWidgetItem(f'J{i+1}'))
            self._joint_table.setItem(i, 1, QTableWidgetItem('-'))
            self._joint_table.setItem(i, 2, QTableWidgetItem('-'))
        j_layout.addWidget(self._joint_table)
        layout.addWidget(joint_grp)

        # TCP 테이블
        tcp_grp = QGroupBox('TCP Pose')
        t_layout = QVBoxLayout(tcp_grp)
        self._tcp_table = QTableWidget(2, 6)
        self._tcp_table.setHorizontalHeaderLabels(['X (mm)', 'Y (mm)', 'Z (mm)', 'Rx (deg)', 'Ry (deg)', 'Rz (deg)'])
        self._tcp_table.setVerticalHeaderLabels(['Value', ''])
        self._tcp_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self._tcp_table.setFixedHeight(80)
        for i in range(6):
            self._tcp_table.setItem(0, i, QTableWidgetItem('-'))
        t_layout.addWidget(self._tcp_table)
        layout.addWidget(tcp_grp)

        # Manipulability
        manip_grp = QGroupBox('Manipulability  (Numerical Jacobian, mixed units)')
        manip_layout = QVBoxLayout(manip_grp)

        # Yoshikawa index + condition number
        row1 = QHBoxLayout()
        row1.addWidget(QLabel('Yoshikawa:'))
        self._lbl_yoshikawa = QLabel('0.000000')
        self._lbl_yoshikawa.setStyleSheet('font-family: monospace; font-weight: bold; font-size: 12px;')
        self._lbl_yoshikawa.setFixedWidth(90)
        self._bar_yoshikawa = QProgressBar()
        self._bar_yoshikawa.setRange(0, 1000)
        self._bar_yoshikawa.setValue(0)
        self._bar_yoshikawa.setTextVisible(False)
        self._bar_yoshikawa.setFixedHeight(16)
        self._bar_yoshikawa.setStyleSheet(
            'QProgressBar { border:1px solid #aaa; border-radius:3px; background:#eee; }'
            'QProgressBar::chunk { background:#4CAF50; border-radius:2px; }'
        )
        row1.addWidget(self._lbl_yoshikawa)
        row1.addWidget(self._bar_yoshikawa, 1)
        row1.addWidget(QLabel('  Cond:'))
        self._lbl_condition = QLabel('∞')
        self._lbl_condition.setStyleSheet('font-family: monospace; font-size: 11px;')
        self._lbl_condition.setFixedWidth(70)
        row1.addWidget(self._lbl_condition)
        manip_layout.addLayout(row1)

        # 6 singular values
        sigma_grid = QGridLayout()
        sigma_grid.setSpacing(3)
        self._lbl_sigmas = []
        self._bar_sigmas = []
        for i in range(6):
            lbl_name = QLabel(f'σ{i+1}')
            lbl_name.setAlignment(Qt.AlignCenter)
            lbl_name.setFixedWidth(22)
            bar = QProgressBar()
            bar.setRange(0, 1000)
            bar.setValue(0)
            bar.setTextVisible(False)
            bar.setFixedHeight(12)
            bar.setStyleSheet(
                'QProgressBar { border:1px solid #aaa; border-radius:2px; background:#eee; }'
                'QProgressBar::chunk { background:#4363d8; border-radius:1px; }'
            )
            val = QLabel('-.---')
            val.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            val.setStyleSheet('font-family: monospace; font-size: 10px;')
            val.setFixedWidth(52)
            col = (i % 3) * 3
            row = i // 3
            sigma_grid.addWidget(lbl_name, row, col)
            sigma_grid.addWidget(bar,      row, col + 1)
            sigma_grid.addWidget(val,      row, col + 2)
            self._lbl_sigmas.append(val)
            self._bar_sigmas.append(bar)
        manip_layout.addLayout(sigma_grid)
        layout.addWidget(manip_grp)

        layout.addStretch()
        return w

    def _status_label(self, text, color):
        lbl = QLabel(text)
        lbl.setStyleSheet(f'background-color:{color}; padding:4px; border-radius:4px;')
        lbl.setFixedWidth(150)
        lbl.setAlignment(Qt.AlignCenter)
        return lbl

    # ── CONTROL + PLOT 탭 (좌: 컨트롤, 우: 플롯) ──────
    def _make_control_plot_tab(self):
        from PyQt5.QtWidgets import QSplitter
        w = QWidget()
        root = QHBoxLayout(w)

        splitter = QSplitter(Qt.Horizontal)

        # ── 좌측: 컨트롤 ──────────────────────────
        left = QWidget()
        left.setMinimumWidth(360)
        left.setMaximumWidth(480)
        layout = QVBoxLayout(left)

        # 로봇 버튼
        btn_grp = QGroupBox('Robot Control')
        btn_layout = QGridLayout(btn_grp)

        btn_enable = QPushButton('Enable')
        btn_enable.setStyleSheet('background-color:#4CAF50; color:white; font-weight:bold;')
        btn_enable.clicked.connect(lambda: self.worker.enable(1))

        btn_disable = QPushButton('Disable')
        btn_disable.clicked.connect(lambda: self.worker.enable(0))

        btn_home = QPushButton('HOME (0°)')
        btn_home.clicked.connect(self.worker.go_home)

        btn_stop = QPushButton('STOP')
        btn_stop.setStyleSheet('background-color:#FF9800; color:white; font-weight:bold;')
        btn_stop.clicked.connect(self.worker.stop)

        btn_estop = QPushButton('E-STOP')
        btn_estop.setStyleSheet('background-color:#f44336; color:white; font-weight:bold; font-size:13px;')
        btn_estop.setFixedHeight(44)
        btn_estop.clicked.connect(self.worker.estop_cmd)

        btn_layout.addWidget(btn_enable,  0, 0)
        btn_layout.addWidget(btn_disable, 0, 1)
        btn_layout.addWidget(btn_home,    0, 2)
        btn_layout.addWidget(btn_stop,    0, 3)
        btn_layout.addWidget(btn_estop,   1, 0, 1, 4)
        layout.addWidget(btn_grp)

        # Manip HOME 그룹
        mhome_grp = QGroupBox('Manipulability HOME  (MoveIt2 collision-aware / fallback: MoveJ vel=8%)')
        mhome_layout = QHBoxLayout(mhome_grp)

        self._btn_go_mhome = QPushButton('Go to Manip HOME')
        self._btn_go_mhome.setStyleSheet('background-color:#2196F3; color:white; font-weight:bold;')
        self._btn_go_mhome.setFixedHeight(36)
        self._btn_go_mhome.setEnabled(False)   # HOME 설정 전까지 비활성
        self._btn_go_mhome.setToolTip('Set Current as HOME을 먼저 눌러 자세를 저장하세요')
        self._btn_go_mhome.clicked.connect(self._on_go_mhome)

        btn_set_mhome = QPushButton('Set Current as HOME')
        btn_set_mhome.setFixedHeight(36)
        btn_set_mhome.setToolTip('현재 관절 각도를 Manip HOME으로 저장 → Go to Manip HOME 활성화')
        btn_set_mhome.clicked.connect(self._on_set_mhome)

        self._lbl_mhome = QLabel('⚠ HOME 미설정 — 원하는 자세로 이동 후 Set 버튼 클릭')
        self._lbl_mhome.setStyleSheet('font-family: monospace; font-size: 9px; color: #e65100;')

        mhome_layout.addWidget(self._btn_go_mhome)
        mhome_layout.addWidget(btn_set_mhome)
        mhome_layout.addWidget(self._lbl_mhome, 1)
        layout.addWidget(mhome_grp)

        # 3D Mouse 제어 그룹
        sm_grp = QGroupBox('3D Mouse Control')
        sm_layout = QHBoxLayout(sm_grp)

        self._btn_sm = QPushButton('3D MOUSE: OFF')
        self._btn_sm.setFixedHeight(44)
        self._btn_sm.setCheckable(True)
        self._btn_sm.setStyleSheet('font-weight:bold; font-size:12px;')
        self._btn_sm.clicked.connect(self._on_sm_toggle)

        self._lbl_sm_state = QLabel('T=(0,0,0)  R=(0,0,0)')
        self._lbl_sm_state.setStyleSheet('color: gray; font-family: monospace;')

        sm_layout.addWidget(self._btn_sm)
        sm_layout.addWidget(self._lbl_sm_state)
        sm_layout.addStretch()
        layout.addWidget(sm_grp)

        # 속도 슬라이더
        vel_grp = QGroupBox('Velocity  (Jog: %  /  SpaceMouse: ×speed, 10=1.0×)')
        vel_layout = QHBoxLayout(vel_grp)
        self._vel_slider = QSlider(Qt.Horizontal)
        self._vel_slider.setRange(1, 50)
        self._vel_slider.setValue(10)
        self._vel_slider.setTickInterval(5)
        self._vel_slider.setTickPosition(QSlider.TicksBelow)
        self._vel_label = QLabel('10 %')
        self._vel_label.setFixedWidth(40)
        self._vel_slider.valueChanged.connect(self._on_vel_changed)
        vel_layout.addWidget(self._vel_slider)
        vel_layout.addWidget(self._vel_label)
        layout.addWidget(vel_grp)

        # 관절 Jog
        jog_j_grp = QGroupBox('Joint Jog  (±2 deg / click)')
        jog_j_layout = QGridLayout(jog_j_grp)
        for i in range(6):
            lbl = QLabel(f'J{i+1}')
            lbl.setAlignment(Qt.AlignCenter)
            btn_p = QPushButton('+')
            btn_m = QPushButton('−')
            btn_p.clicked.connect(lambda _, ax=i: self.worker.move_joint_step(ax, +1))
            btn_m.clicked.connect(lambda _, ax=i: self.worker.move_joint_step(ax, -1))
            col = (i % 3) * 3
            row = i // 3
            jog_j_layout.addWidget(lbl,   row, col)
            jog_j_layout.addWidget(btn_m, row, col + 1)
            jog_j_layout.addWidget(btn_p, row, col + 2)
        layout.addWidget(jog_j_grp)

        # 카테시안 Jog (Base frame)
        jog_c_grp = QGroupBox('Cartesian Jog — Base frame  (±5 mm / deg / click)')
        jog_c_layout = QGridLayout(jog_c_grp)
        axes = ['X', 'Y', 'Z', 'Rx', 'Ry', 'Rz']
        for i, ax in enumerate(axes):
            lbl = QLabel(ax)
            lbl.setAlignment(Qt.AlignCenter)
            btn_p = QPushButton('+')
            btn_m = QPushButton('−')
            btn_p.clicked.connect(lambda _, a=i: self.worker.move_cart_step(a, +1))
            btn_m.clicked.connect(lambda _, a=i: self.worker.move_cart_step(a, -1))
            col = (i % 3) * 3
            row = i // 3
            jog_c_layout.addWidget(lbl,   row, col)
            jog_c_layout.addWidget(btn_m, row, col + 1)
            jog_c_layout.addWidget(btn_p, row, col + 2)
        layout.addWidget(jog_c_grp)

        # SpaceMouse 명령값 표시
        cmd_grp = QGroupBox('Command Delta  [X Y Z Rx Ry Rz]  (SpaceMouse: mm·cycle⁻¹ / Jog: mm·deg)')
        cmd_gl = QGridLayout(cmd_grp)
        cmd_gl.setSpacing(3)
        cmd_axes = ['X', 'Y', 'Z', 'Rx', 'Ry', 'Rz']
        self._cmd_bars  = []   # QProgressBar (0~200, 중앙=100이 0)
        self._cmd_vals  = []   # QLabel (숫자)
        for i, name in enumerate(cmd_axes):
            row, col_base = divmod(i, 3)
            lbl = QLabel(name)
            lbl.setAlignment(Qt.AlignCenter)
            lbl.setFixedWidth(28)

            bar = QProgressBar()
            bar.setRange(0, 200)
            bar.setValue(100)         # 중앙 = 0
            bar.setTextVisible(False)
            bar.setFixedHeight(14)
            bar.setStyleSheet(
                'QProgressBar { border:1px solid #aaa; border-radius:3px; background:#eee; }'
                'QProgressBar::chunk { background:#4363d8; border-radius:2px; }'
            )

            val_lbl = QLabel('+0.000')
            val_lbl.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            val_lbl.setStyleSheet('font-family: monospace; font-size: 10px;')
            val_lbl.setFixedWidth(52)

            cmd_gl.addWidget(lbl,     row, col_base * 3)
            cmd_gl.addWidget(bar,     row, col_base * 3 + 1)
            cmd_gl.addWidget(val_lbl, row, col_base * 3 + 2)
            self._cmd_bars.append(bar)
            self._cmd_vals.append(val_lbl)
        layout.addWidget(cmd_grp)

        # 실시간 TCP 위치 표시
        tcp_grp = QGroupBox('Current TCP Pose (Base frame)')
        tcp_gl = QGridLayout(tcp_grp)
        tcp_gl.setSpacing(4)
        axes_labels = ['X (mm)', 'Y (mm)', 'Z (mm)', 'Rx (deg)', 'Ry (deg)', 'Rz (deg)']
        self._ctrl_tcp_vals = []
        for i, name in enumerate(axes_labels):
            row, col = divmod(i, 3)
            lbl = QLabel(name)
            lbl.setAlignment(Qt.AlignCenter)
            lbl.setStyleSheet('color: gray; font-size: 8px;')
            val = QLabel('-.--')
            val.setAlignment(Qt.AlignCenter)
            val.setStyleSheet('font-family: monospace; font-weight: bold; font-size: 11px;')
            tcp_gl.addWidget(lbl, row * 2,     col)
            tcp_gl.addWidget(val, row * 2 + 1, col)
            self._ctrl_tcp_vals.append(val)
        layout.addWidget(tcp_grp)

        layout.addStretch()
        splitter.addWidget(left)

        # ── 우측: 플롯 ────────────────────────────
        pg.setConfigOption('background', 'w')
        pg.setConfigOption('foreground', 'k')

        self._plot_widget = pg.GraphicsLayoutWidget()
        colors = ['#e6194b', '#3cb44b', '#4363d8', '#f58231', '#911eb4', '#42d4f4']
        self._curves = []

        for i in range(6):
            row, col = divmod(i, 2)
            p = self._plot_widget.addPlot(row=row, col=col, title=f'J{i+1}')
            p.setLabel('left', 'deg')
            p.setLabel('bottom', 's')
            p.setYRange(-180, 180)
            curve = p.plot(pen=pg.mkPen(colors[i], width=2))
            self._curves.append(curve)

        splitter.addWidget(self._plot_widget)
        splitter.setStretchFactor(0, 0)
        splitter.setStretchFactor(1, 1)

        root.addWidget(splitter)
        return w

    def _on_set_mhome(self):
        j = self.worker.joints
        self.worker.set_home_manip_joints(j)
        self._lbl_mhome.setText('J: [' + ', '.join(f'{v:.1f}' for v in j) + ']')
        self._lbl_mhome.setStyleSheet('font-family: monospace; font-size: 9px; color: #2e7d32;')
        self._btn_go_mhome.setEnabled(True)

    def _on_go_mhome(self):
        from PyQt5.QtWidgets import QMessageBox
        j = RobotWorker._home_manip_joints
        moveit_available = MoveItClient.ping()
        method_str = ('MoveIt2 (collision-aware)' if moveit_available
                      else 'MoveJ vel=8%  ⚠ MoveIt2 Docker 미연결 — 충돌 체크 없음')
        msg = QMessageBox(self)
        msg.setWindowTitle('Manip HOME 이동 확인')
        msg.setText(
            f'저장된 HOME 자세로 이동합니다.\n\n'
            f'J: [{", ".join(f"{v:.1f}" for v in j)}]\n\n'
            f'경로 계획: {method_str}\n\n'
            '⚠ 로봇 주변에 사람/장애물이 없는지 확인하세요.\n'
            '이동 중 비상정지 버튼을 손에 들고 있으세요.'
        )
        msg.setStandardButtons(QMessageBox.Ok | QMessageBox.Cancel)
        msg.setDefaultButton(QMessageBox.Cancel)
        if msg.exec_() == QMessageBox.Ok:
            if moveit_available:
                threading.Thread(target=self._go_mhome_moveit, args=(j,), daemon=True).start()
            else:
                threading.Thread(target=self.worker.go_home_manip, daemon=True).start()

    def _go_mhome_moveit(self, joints_deg: list):
        """
        MoveIt2(fake hardware)로 경로 계획 → waypoints 수신 →
        Python SDK MoveJ로 각 경유점 순서대로 실행.
        """
        from PyQt5.QtWidgets import QMessageBox

        current_joints = self.worker.joints
        ok, waypoints, msg_str = MoveItClient.plan(current_joints, joints_deg)
        if not ok or not waypoints:
            err_msg = (f'경로 계획 실패:\n{msg_str}\n\n'
                       'MoveIt2 Docker가 실행 중인지 확인하세요.\n'
                       '(Docker 미연결 시 다시 누르면 MoveJ 폴백으로 이동)')
            from PyQt5.QtCore import QTimer
            from PyQt5.QtWidgets import QMessageBox
            QTimer.singleShot(0, lambda: QMessageBox.warning(
                self, 'MoveIt2 오류', err_msg))
            return

        # 궤적 간소화: waypoints가 많을 경우 균등 간격으로 추출 (최대 8경유점)
        MAX_WP = 8
        if len(waypoints) <= MAX_WP:
            key_wps = waypoints
        else:
            step    = max(1, len(waypoints) // MAX_WP)
            key_wps = waypoints[::step]
            if key_wps[-1] != waypoints[-1]:
                key_wps.append(waypoints[-1])

        print(f'[MoveIt2 HOME] {len(waypoints)} waypoints → {len(key_wps)} 경유점 실행')

        self.worker._stop_sm()
        for i, wp in enumerate(key_wps):
            print(f'[MoveIt2 HOME] 경유점 {i+1}/{len(key_wps)}: {[round(v,2) for v in wp]}')
            with self.worker.robot_lock:
                err = self.worker.robot.MoveJ(joint_pos=wp, tool=0, user=0, vel=8)
            if err != 0:
                err_msg = f'MoveJ 실패 (err={err}, waypoint {i+1}/{len(key_wps)})'
                print(f'[MoveIt2 HOME] {err_msg} — 정지')
                from PyQt5.QtCore import QTimer
                from PyQt5.QtWidgets import QMessageBox
                QTimer.singleShot(0, lambda m=err_msg: QMessageBox.warning(
                    self, 'MoveIt2 HOME 오류', m))
                return
            self.worker._wait_motion_done(timeout=60)

        print('[MoveIt2 HOME] 완료')

    def _on_vel_changed(self, val):
        self._vel_label.setText(f'{val} %')
        self.worker.set_vel(val)

    def _on_sm_toggle(self, checked):
        self.worker.sm_controller.set_active(checked)
        if checked:
            self._btn_sm.setText('3D MOUSE: ON')
            self._btn_sm.setStyleSheet(
                'font-weight:bold; font-size:12px; background-color:#4CAF50; color:white;')
        else:
            self._btn_sm.setText('3D MOUSE: OFF')
            self._btn_sm.setStyleSheet('font-weight:bold; font-size:12px;')

    # ── 디스플레이 갱신 ───────────────────────────
    def _update_display(self):
        # 버튼 재활성화는 맨 먼저 — exception이 아래에서 나도 항상 실행
        if not self._weld_busy:
            self._btn_weld_movel.setEnabled(True)
            self._btn_weld.setEnabled(True)
            self._btn_eef_go.setEnabled(True)

        joints = self.worker.joints
        speeds = self.worker.speeds
        pose   = self.worker.pose
        estop  = self.worker.estop
        done   = self.worker.motion_done

        # 관절 테이블
        for i in range(6):
            self._joint_table.item(i, 1).setText(f'{joints[i]:.3f}')
            self._joint_table.item(i, 2).setText(f'{speeds[i]:.3f}')

        # TCP 테이블 (ROBOT 탭)
        for i in range(6):
            self._tcp_table.item(0, i).setText(f'{pose[i]:.2f}')

        # TCP 실시간 표시 (CONTROL 탭)
        for i, val_lbl in enumerate(self._ctrl_tcp_vals):
            val_lbl.setText(f'{pose[i]:.2f}')

        # 명령값 표시 (SpaceMouse or Cart Jog 공용)
        delta = self.worker.display_delta
        # 번역축 최대 TRANS_SCALE, 회전축 최대 ROT_SCALE 기준으로 정규화
        from spacemouse_control import TRANS_SCALE, ROT_SCALE
        max_vals = [TRANS_SCALE] * 3 + [ROT_SCALE] * 3
        for i, (bar, val_lbl) in enumerate(zip(self._cmd_bars, self._cmd_vals)):
            d = delta[i]
            norm = d / max_vals[i] if max_vals[i] != 0 else 0.0
            norm = max(-1.0, min(1.0, norm))
            bar.setValue(int(100 + norm * 100))
            val_lbl.setText(f'{d:+.4f}')

        # 상태 레이블
        if estop:
            self._lbl_estop.setText('E-STOP: ON')
            self._lbl_estop.setStyleSheet('background-color:red; color:white; padding:4px; border-radius:4px;')
        else:
            self._lbl_estop.setText('E-STOP: OFF')
            self._lbl_estop.setStyleSheet('background-color:#4CAF50; color:white; padding:4px; border-radius:4px;')

        if done:
            self._lbl_motion.setText('Motion: Done')
            self._lbl_motion.setStyleSheet('background-color:#4CAF50; color:white; padding:4px; border-radius:4px;')
        else:
            self._lbl_motion.setText('Motion: Moving')
            self._lbl_motion.setStyleSheet('background-color:#FF9800; color:white; padding:4px; border-radius:4px;')

        # 플롯 데이터 추가
        t = time.time() - self._t0
        self._plot_time.append(t)
        for i in range(6):
            self._plot_joints[i].append(joints[i])

        # 오래된 데이터 제거
        cutoff = t - PLOT_SECS
        while self._plot_time and self._plot_time[0] < cutoff:
            self._plot_time.pop(0)
            for i in range(6):
                self._plot_joints[i].pop(0)

        # 곡선 갱신
        t_arr = np.array(self._plot_time)
        for i, curve in enumerate(self._curves):
            curve.setData(t_arr, np.array(self._plot_joints[i]))

        # Manipulability 표시
        w, sigmas, cond = self.worker.manipulability
        self._lbl_yoshikawa.setText(f'{w:.6f}')
        # Yoshikawa 바: 로봇마다 범위 다름 → 로그 스케일 0~1000
        import math
        if w > 0:
            bar_val = int(min(1000, math.log10(1 + w * 100) / math.log10(101) * 1000))
        else:
            bar_val = 0
        self._bar_yoshikawa.setValue(bar_val)
        # 색상: cond < 20 → green, 20~100 → orange, >100 → red
        if cond < 20:
            chunk_color = '#4CAF50'
        elif cond < 100:
            chunk_color = '#FF9800'
        else:
            chunk_color = '#f44336'
        self._bar_yoshikawa.setStyleSheet(
            'QProgressBar { border:1px solid #aaa; border-radius:3px; background:#eee; }'
            f'QProgressBar::chunk {{ background:{chunk_color}; border-radius:2px; }}'
        )
        if math.isinf(cond) or cond > 9999:
            self._lbl_condition.setText('∞')
        else:
            self._lbl_condition.setText(f'{cond:.1f}')
        sigma_max = sigmas[0] if sigmas[0] > 0 else 1.0
        for i, (bar, lbl) in enumerate(zip(self._bar_sigmas, self._lbl_sigmas)):
            s = sigmas[i] if i < len(sigmas) else 0.0
            bar.setValue(int(s / sigma_max * 1000) if sigma_max > 0 else 0)
            lbl.setText(f'{s:.3f}')

        # SpaceMouse 상태 표시 및 버튼 동기화
        sm = self.worker.sm.get_state()
        sm_active = self.worker.sm_controller.active
        self._lbl_sm_state.setText(
            f'T=({sm.tx:+.2f},{sm.ty:+.2f},{sm.tz:+.2f})  '
            f'R=({sm.rx:+.2f},{sm.ry:+.2f},{sm.rz:+.2f})'
        )
        # 3D마우스 버튼으로 토글됐을 때 GUI 버튼 상태도 동기화
        if self._btn_sm.isChecked() != sm_active:
            self._btn_sm.setChecked(sm_active)
            self._on_sm_toggle(sm_active)

    # ── WELD LINE 탭 ─────────────────────────────────────────────────────────
    def _make_weld_tab(self):
        w = QWidget()
        layout = QVBoxLayout(w)

        # ── 안내 ─────────────────────────────────────────────────────────────
        info = QLabel(
            '1. 용접 시작점으로 로봇 조그 이동 → [Set End Point]로 끝점 기록\n'
            '2. 로봇을 시작점에 위치시킨 뒤 → [Execute (MoveL)] 클릭\n'
            '   (현재 위치 → 끝점까지 TCP 직선 이동, 자기충돌 체크 없음)\n'
            '3. 자기충돌 체크가 필요하면 Docker 켜고 [Plan & Execute (MoveIt2)]'
        )
        info.setStyleSheet('color:#555; font-size:10px; padding:4px;')
        layout.addWidget(info)

        # ── 시작/끝점 ─────────────────────────────────────────────────────────
        pts_grp = QGroupBox('Weld Points  [X(mm)  Y(mm)  Z(mm)  Rx(deg)  Ry(deg)  Rz(deg)]')
        pts_layout = QGridLayout(pts_grp)
        labels = ['X', 'Y', 'Z', 'Rx', 'Ry', 'Rz']

        # 헤더
        for col, lbl in enumerate(labels):
            h = QLabel(lbl)
            h.setAlignment(Qt.AlignCenter)
            h.setStyleSheet('font-weight:bold; color:#333;')
            pts_layout.addWidget(h, 0, col + 1)

        # 시작점 행
        pts_layout.addWidget(QLabel('Start'), 1, 0)
        self._weld_start_edits = []
        for col in range(6):
            e = QLineEdit('0.000')
            e.setAlignment(Qt.AlignRight)
            e.setStyleSheet('font-family:monospace;')
            pts_layout.addWidget(e, 1, col + 1)
            self._weld_start_edits.append(e)

        btn_set_start = QPushButton('Set Start Point\n(현재 TCP)')
        btn_set_start.setFixedHeight(44)
        btn_set_start.setStyleSheet('background:#607D8B; color:white; font-weight:bold;')
        btn_set_start.clicked.connect(self._weld_set_start)
        pts_layout.addWidget(btn_set_start, 1, 7)

        # 끝점 행
        pts_layout.addWidget(QLabel('End'), 2, 0)
        self._weld_end_edits = []
        for col in range(6):
            e = QLineEdit('0.000')
            e.setAlignment(Qt.AlignRight)
            e.setStyleSheet('font-family:monospace;')
            pts_layout.addWidget(e, 2, col + 1)
            self._weld_end_edits.append(e)

        btn_set_end = QPushButton('Set End Point\n(현재 TCP)')
        btn_set_end.setFixedHeight(44)
        btn_set_end.setStyleSheet('background:#455A64; color:white; font-weight:bold;')
        btn_set_end.clicked.connect(self._weld_set_end)
        pts_layout.addWidget(btn_set_end, 2, 7)

        layout.addWidget(pts_grp)

        # ── 파라미터 ──────────────────────────────────────────────────────────
        param_grp = QGroupBox('Parameters')
        param_layout = QHBoxLayout(param_grp)
        param_layout.addWidget(QLabel('Step (mm):'))
        self._weld_step_edit = QLineEdit('1.0')
        self._weld_step_edit.setFixedWidth(60)
        self._weld_step_edit.setToolTip('직선 분할 간격 (mm). 작을수록 정밀, 0.5~2.0 권장')
        param_layout.addWidget(self._weld_step_edit)
        param_layout.addWidget(QLabel('  Weld Vel (%):'))
        self._weld_vel_edit = QLineEdit('5')
        self._weld_vel_edit.setFixedWidth(50)
        self._weld_vel_edit.setToolTip('MoveJ 실행 속도 (%). 용접은 저속 권장')
        param_layout.addWidget(self._weld_vel_edit)
        param_layout.addStretch()
        layout.addWidget(param_grp)

        # ── 실행 버튼 ─────────────────────────────────────────────────────────
        exec_grp = QGroupBox('Execute')
        exec_layout = QHBoxLayout(exec_grp)

        self._btn_weld_movel = QPushButton('Execute (MoveL)\n도커 불필요 · SDK 직선')
        self._btn_weld_movel.setFixedHeight(48)
        self._btn_weld_movel.setStyleSheet(
            'background:#2E7D32; color:white; font-weight:bold; font-size:11px;')
        self._btn_weld_movel.clicked.connect(self._on_weld_movel)
        exec_layout.addWidget(self._btn_weld_movel)

        self._btn_weld = QPushButton('Plan & Execute (MoveIt2)\n충돌회피 · 도커 필요')
        self._btn_weld.setFixedHeight(48)
        self._btn_weld.setStyleSheet(
            'background:#E64A19; color:white; font-weight:bold; font-size:11px;')
        self._btn_weld.clicked.connect(self._on_weld_execute)
        exec_layout.addWidget(self._btn_weld)

        layout.addWidget(exec_grp)

        # ── EEF 기준 델타 이동 ────────────────────────────────────────────────
        eef_grp = QGroupBox('EEF 기준 이동  (End-Effector 좌표계 delta → MoveL)')
        eef_layout = QHBoxLayout(eef_grp)
        eef_layout.addWidget(QLabel('dX (mm):'))
        self._eef_dx = QLineEdit('0.0')
        self._eef_dx.setFixedWidth(65)
        eef_layout.addWidget(self._eef_dx)
        eef_layout.addWidget(QLabel('  dY (mm):'))
        self._eef_dy = QLineEdit('0.0')
        self._eef_dy.setFixedWidth(65)
        eef_layout.addWidget(self._eef_dy)
        eef_layout.addWidget(QLabel('  dZ (mm):'))
        self._eef_dz = QLineEdit('0.0')
        self._eef_dz.setFixedWidth(65)
        eef_layout.addWidget(self._eef_dz)
        eef_layout.addWidget(QLabel('  Vel (%):'))
        self._eef_vel = QLineEdit('10')
        self._eef_vel.setFixedWidth(45)
        eef_layout.addWidget(self._eef_vel)
        self._btn_eef_go = QPushButton('Go (MoveL)')
        self._btn_eef_go.setFixedWidth(100)
        self._btn_eef_go.setStyleSheet('background:#1565C0; color:white; font-weight:bold;')
        self._btn_eef_go.clicked.connect(self._on_eef_delta)
        eef_layout.addWidget(self._btn_eef_go)
        eef_layout.addStretch()
        layout.addWidget(eef_grp)

        # ── 실시간 로그 창 ────────────────────────────────────────────────────
        from PyQt5.QtWidgets import QPlainTextEdit
        log_grp = QGroupBox('Planning Log  (실시간)')
        log_layout = QVBoxLayout(log_grp)
        self._weld_log = QPlainTextEdit()
        self._weld_log.setReadOnly(True)
        self._weld_log.setFixedHeight(180)
        self._weld_log.setStyleSheet(
            'font-family:monospace; font-size:10px; background:#1e1e1e; color:#d4d4d4;')
        log_layout.addWidget(self._weld_log)
        layout.addWidget(log_grp)
        # 시그널 연결 (스레드 → GUI 스레드 안전 전달)
        self._weld_log_signal.connect(self._weld_log.appendPlainText)
        self._weld_done_signal.connect(self._on_weld_done)

        layout.addStretch()
        return w

    def _weld_log_append(self, msg: str):
        """로그창에 한 줄 추가 — 어느 스레드에서도 안전."""
        ts = time.strftime('%H:%M:%S')
        self._weld_log_signal.emit(f'[{ts}] {msg}')

    def _weld_set_start(self):
        pose = self.worker.pose
        for i, e in enumerate(self._weld_start_edits):
            e.setText(f'{pose[i]:.3f}')
        self._weld_log_append(f'Start 설정: {[round(v,2) for v in pose]}')

    def _weld_set_end(self):
        pose = self.worker.pose
        for i, e in enumerate(self._weld_end_edits):
            e.setText(f'{pose[i]:.3f}')
        self._weld_log_append(f'End 설정: {[round(v,2) for v in pose]}')

    def _on_weld_movel(self):
        """FAIRINO SDK MoveL로 직선 이동 — Docker 불필요."""
        from PyQt5.QtWidgets import QMessageBox
        try:
            start = [float(e.text()) for e in self._weld_start_edits]
            end   = [float(e.text()) for e in self._weld_end_edits]
            vel   = int(self._weld_vel_edit.text())
        except ValueError:
            QMessageBox.warning(self, 'Weld Line', '숫자 입력 오류')
            return

        dist = sum((end[i]-start[i])**2 for i in range(3))**0.5
        if dist < 1.0:
            QMessageBox.warning(self, 'Weld Line', f'거리가 너무 가깝습니다 ({dist:.1f}mm)')
            return

        msg = QMessageBox(self)
        msg.setWindowTitle('MoveL 용접 실행 확인')
        msg.setText(
            f'TCP 직선 경로로 이동합니다 (로봇 내부 IK).\n\n'
            f'  시작: {[round(v,1) for v in start]}\n'
            f'  끝:   {[round(v,1) for v in end]}\n'
            f'  거리: {dist:.1f}mm  /  속도: {vel}%\n\n'
            '⚠ 경로 상 장애물 없는지 확인 후 OK를 누르세요.'
        )
        msg.setStandardButtons(QMessageBox.Ok | QMessageBox.Cancel)
        msg.setDefaultButton(QMessageBox.Cancel)
        if msg.exec_() != QMessageBox.Ok:
            return

        self._weld_busy = True
        self._btn_weld_movel.setEnabled(False)
        self._weld_log.clear()
        self._weld_log_append(f'MoveL 끝점으로 이동 중...')
        threading.Thread(target=self._weld_movel_thread,
                         args=(start, end, vel), daemon=True).start()

    def _weld_movel_thread(self, start, end, vel):
        log = self._weld_log_append

        def done():
            self._weld_log_signal.emit('')
            self._weld_busy = False
            QTimer.singleShot(0, lambda: self._btn_weld_movel.setEnabled(True))

        try:
            self.worker._stop_sm()

            # 안전 코드 확인
            with self.worker.robot_lock:
                sc = self.worker.robot.GetSafetyCode()
            if sc != 0:
                log(f'[ERROR] Safety Code={sc} — Enable 버튼 먼저 누르세요')
                return

            # 현재 위치 → 끝점으로 MoveL (시작점 이동 없음 — 미리 조그해서 위치시킬 것)
            log(f'끝점으로 MoveL 직선 이동 (vel={vel}%)')
            log(f'  목표: {[round(v,1) for v in end]}')
            with self.worker.robot_lock:
                err = self.worker.robot.MoveL(desc_pos=end, tool=0, user=0, vel=float(vel))
            log(f'  MoveL err={err}')
            if err != 0:
                log(f'[ERROR] MoveL 실패 (err={err})')
                return
            self.worker._wait_motion_done(timeout=120)
            log('완료.')

        except Exception as e:
            log(f'[EXCEPTION] {e}')
        finally:
            done()

    def _on_weld_execute(self):
        from PyQt5.QtWidgets import QMessageBox
        try:
            start = [float(e.text()) for e in self._weld_start_edits]
            end   = [float(e.text()) for e in self._weld_end_edits]
            step  = float(self._weld_step_edit.text())
            vel   = int(self._weld_vel_edit.text())
        except ValueError:
            QMessageBox.warning(self, 'Weld Line', '숫자 입력 오류')
            return

        dist = sum((end[i] - start[i])**2 for i in range(3))**0.5
        if dist < 1.0:
            QMessageBox.warning(self, 'Weld Line', f'시작점과 끝점 거리가 너무 가깝습니다 ({dist:.1f}mm)')
            return

        if not MoveItClient.ping():
            QMessageBox.warning(self, 'Weld Line',
                                'MoveIt2 Docker 미연결 (포트 9999)\n'
                                'docker compose -f docker-compose.fairino.yml up 을 먼저 실행하세요.')
            return

        msg = QMessageBox(self)
        msg.setWindowTitle('Weld Line 실행 확인')
        msg.setText(
            f'직선 용접 경로를 실행합니다.\n\n'
            f'  거리: {dist:.1f} mm\n'
            f'  Step: {step} mm  →  약 {int(dist/step)+1} 경유점\n'
            f'  속도: {vel}%\n\n'
            '⚠ 로봇 주변 안전 확인 후 OK를 누르세요.'
        )
        msg.setStandardButtons(QMessageBox.Ok | QMessageBox.Cancel)
        msg.setDefaultButton(QMessageBox.Cancel)
        if msg.exec_() != QMessageBox.Ok:
            return

        self._weld_busy = True
        self._btn_weld.setEnabled(False)
        self._weld_log.clear()
        self._weld_log_append('Cartesian 경로 계획 시작...')
        threading.Thread(
            target=self._weld_thread, args=(start, end, step, vel), daemon=True).start()

    def _on_weld_done(self):
        pass   # 버튼 재활성화는 _update_display 의 _weld_busy 폴링으로 처리

    def _weld_thread(self, start, end, step, vel):
        log = self._weld_log_append

        def done():
            self._weld_log_signal.emit('')
            self._weld_busy = False
            QTimer.singleShot(0, lambda: self._btn_weld.setEnabled(True))

        current_joints = self.worker.joints
        ok, waypoints, fraction, msg_str = MoveItClient.plan_cartesian(
            current_joints, start, end, step,
            progress_cb=log)   # 실시간 로그 스트리밍

        if not ok:
            log(f'[ERROR] 계획 실패: {msg_str}')
            done()
            return

        log(f'계획 완료 ({len(waypoints)} 경유점, {fraction*100:.1f}%). 실행 시작...')

        self.worker._stop_sm()
        for i, wp in enumerate(waypoints):
            if i % max(1, len(waypoints)//10) == 0:   # 10% 간격으로만 로그
                log(f'실행 {i+1}/{len(waypoints)}  ({(i+1)/len(waypoints)*100:.0f}%)')
            with self.worker.robot_lock:
                err = self.worker.robot.MoveJ(joint_pos=wp, tool=0, user=0, vel=vel)
            if err != 0:
                log(f'[ERROR] MoveJ 실패 (err={err}, step {i+1}/{len(waypoints)})')
                done()
                return
            self.worker._wait_motion_done(timeout=60)

        log(f'완료. {len(waypoints)} 경유점 전체 실행.')
        done()

    # ── RECORD 탭 ─────────────────────────────────────────────────────────────
    def _make_record_tab(self):
        w = QWidget()
        layout = QVBoxLayout(w)

        # 안내
        info = QLabel(
            '관절 각도 / TCP 포즈 / 관절 속도를 HDF5로 기록합니다.\n'
            '기록 중에는 로봇을 자유롭게 움직여도 됩니다 (조그/SpaceMouse 병행 가능).\n'
            '저장 파일: <저장 디렉토리>/episode_N.hdf5'
        )
        info.setStyleSheet('color:#555; font-size:10px; padding:4px;')
        layout.addWidget(info)

        # 저장 경로
        dir_grp = QGroupBox('저장 디렉토리')
        dir_layout = QHBoxLayout(dir_grp)
        self._rec_dir_edit = QLineEdit(self._rec_save_dir)
        dir_layout.addWidget(self._rec_dir_edit)
        btn_browse = QPushButton('Browse')
        btn_browse.setFixedWidth(70)
        btn_browse.clicked.connect(self._rec_browse)
        dir_layout.addWidget(btn_browse)
        layout.addWidget(dir_grp)

        # 파라미터
        param_grp = QGroupBox('Parameters')
        param_layout = QHBoxLayout(param_grp)
        param_layout.addWidget(QLabel('샘플링 Hz:'))
        self._rec_hz_edit = QLineEdit('50')
        self._rec_hz_edit.setFixedWidth(50)
        self._rec_hz_edit.setToolTip('기록 주파수 (Hz). robot API 직접 호출 — 실제 달성 가능 Hz는 네트워크 속도에 따라 다름')
        param_layout.addWidget(self._rec_hz_edit)
        param_layout.addStretch()
        layout.addWidget(param_grp)

        # 버튼
        btn_grp = QGroupBox('Control')
        btn_layout = QHBoxLayout(btn_grp)

        self._btn_rec_start = QPushButton('● Record')
        self._btn_rec_start.setFixedHeight(48)
        self._btn_rec_start.setStyleSheet(
            'background:#C62828; color:white; font-weight:bold; font-size:13px;')
        self._btn_rec_start.clicked.connect(self._on_rec_start)
        btn_layout.addWidget(self._btn_rec_start)

        self._btn_rec_stop = QPushButton('■ Stop & Save')
        self._btn_rec_stop.setFixedHeight(48)
        self._btn_rec_stop.setStyleSheet(
            'background:#37474F; color:white; font-weight:bold; font-size:13px;')
        self._btn_rec_stop.setEnabled(False)
        self._btn_rec_stop.clicked.connect(self._on_rec_stop)
        btn_layout.addWidget(self._btn_rec_stop)

        layout.addWidget(btn_grp)

        # 상태
        stat_grp = QGroupBox('Status')
        stat_layout = QVBoxLayout(stat_grp)
        self._rec_status_lbl = QLabel('대기 중')
        self._rec_status_lbl.setStyleSheet('font-size:12px; font-weight:bold; padding:4px;')
        stat_layout.addWidget(self._rec_status_lbl)
        self._rec_log = QPlainTextEdit()
        self._rec_log.setReadOnly(True)
        self._rec_log.setFixedHeight(200)
        self._rec_log.setStyleSheet(
            'font-family:monospace; font-size:10px; background:#1e1e1e; color:#d4d4d4;')
        stat_layout.addWidget(self._rec_log)
        layout.addWidget(stat_grp)

        # 시그널 연결
        self._rec_status_signal.connect(self._rec_log.appendPlainText)

        layout.addStretch()
        return w

    def _rec_browse(self):
        d = QFileDialog.getExistingDirectory(self, '저장 디렉토리 선택',
                                             self._rec_dir_edit.text())
        if d:
            self._rec_dir_edit.setText(d)

    def _on_rec_start(self):
        if self._rec_running:
            return
        try:
            hz = float(self._rec_hz_edit.text())
            hz = max(1.0, min(50.0, hz))
        except ValueError:
            hz = 50.0
        self._rec_save_dir = self._rec_dir_edit.text().strip()
        self._rec_data = []
        self._rec_running = True
        self._btn_rec_start.setEnabled(False)
        self._btn_rec_stop.setEnabled(True)
        self._rec_status_lbl.setText('● 기록 중...')
        self._rec_status_lbl.setStyleSheet(
            'font-size:12px; font-weight:bold; padding:4px; color:#C62828;')
        self._rec_log.clear()
        self._rec_status_signal.emit(f'[{time.strftime("%H:%M:%S")}] 기록 시작 ({hz:.0f} Hz)')
        self._rec_thread = threading.Thread(
            target=self._rec_loop, args=(hz,), daemon=True)
        self._rec_thread.start()

    def _on_rec_stop(self):
        if not self._rec_running:
            return
        self._rec_running = False
        self._btn_rec_stop.setEnabled(False)
        self._rec_status_signal.emit(f'[{time.strftime("%H:%M:%S")}] 기록 중단 — 저장 중...')

    def _rec_loop(self, hz):
        """robot API를 직접 호출하여 최대 50Hz로 기록 (state_loop 캐시 우회)."""
        period = 1.0 / hz
        t0 = time.time()
        while self._rec_running:
            tick = time.time()
            ts   = tick - t0
            try:
                with self.worker.robot_lock:
                    ej, joints = self.worker.robot.GetActualJointPosDegree()
                    ep, pose   = self.worker.robot.GetActualTCPPose()
                    es, speeds = self.worker.robot.GetActualJointSpeedsDegree()
                if ej == 0 and ep == 0 and es == 0:
                    self._rec_data.append({
                        'timestamp': ts,
                        'q_pos':     list(joints),
                        'tcp_pose':  list(pose),
                        'q_vel':     list(speeds),
                    })
            except Exception as e:
                self._rec_status_signal.emit(f'[WARN] 읽기 오류: {e}')
            elapsed = time.time() - tick
            time.sleep(max(0.0, period - elapsed))

        # 저장
        n = len(self._rec_data)
        if n == 0:
            self._rec_status_signal.emit('샘플 없음 — 저장 취소')
            self._rec_done()
            return

        try:
            os.makedirs(self._rec_save_dir, exist_ok=True)
            existing = [f for f in os.listdir(self._rec_save_dir)
                        if f.startswith('episode_') and f.endswith('.hdf5')]
            indices  = []
            for f in existing:
                try:
                    indices.append(int(f.split('_')[1].split('.')[0]))
                except (IndexError, ValueError):
                    pass
            ep_idx   = max(indices) + 1 if indices else 0
            out_path = os.path.join(self._rec_save_dir, f'episode_{ep_idx}.hdf5')

            with h5py.File(out_path, 'w') as hf:
                hf.create_dataset('timestamp', data=np.array([d['timestamp'] for d in self._rec_data], dtype=np.float64))
                hf.create_dataset('q_pos',     data=np.array([d['q_pos']    for d in self._rec_data], dtype=np.float32))
                hf.create_dataset('tcp_pose',  data=np.array([d['tcp_pose'] for d in self._rec_data], dtype=np.float32))
                hf.create_dataset('q_vel',     data=np.array([d['q_vel']    for d in self._rec_data], dtype=np.float32))
                hf.attrs['hz']      = hz
                hf.attrs['n_steps'] = n

            dur = self._rec_data[-1]['timestamp']
            self._rec_status_signal.emit(
                f'[{time.strftime("%H:%M:%S")}] 저장 완료: {out_path}\n'
                f'  샘플: {n}  /  시간: {dur:.1f}s  /  실효 Hz: {n/dur:.1f}'
            )
        except Exception as e:
            self._rec_status_signal.emit(f'[ERROR] 저장 실패: {e}')

        self._rec_done()

    def _rec_done(self):
        self._rec_running = False
        # GUI 업데이트는 메인 스레드에서 — QTimer.singleShot 사용
        QTimer.singleShot(0, self._rec_done_gui)

    def _rec_done_gui(self):
        self._btn_rec_start.setEnabled(True)
        self._btn_rec_stop.setEnabled(False)
        self._rec_status_lbl.setText('완료')
        self._rec_status_lbl.setStyleSheet(
            'font-size:12px; font-weight:bold; padding:4px; color:#2E7D32;')

    def _on_eef_delta(self):
        """EEF 좌표계 delta → base 좌표계 변환 후 MoveL 실행."""
        from PyQt5.QtWidgets import QMessageBox
        try:
            dx = float(self._eef_dx.text())
            dy = float(self._eef_dy.text())
            dz = float(self._eef_dz.text())
            vel = int(self._eef_vel.text())
        except ValueError:
            QMessageBox.warning(self, 'EEF 이동', '숫자 입력 오류')
            return

        dist = (dx**2 + dy**2 + dz**2) ** 0.5
        if dist < 0.1:
            QMessageBox.warning(self, 'EEF 이동', 'delta 크기가 너무 작습니다')
            return

        self._weld_busy = True
        self._btn_eef_go.setEnabled(False)
        self._weld_log_append(f'EEF delta ({dx:.1f}, {dy:.1f}, {dz:.1f}) mm  vel={vel}%')
        threading.Thread(
            target=self._eef_delta_thread, args=(dx, dy, dz, vel), daemon=True).start()

    def _eef_delta_thread(self, dx, dy, dz, vel):
        log = self._weld_log_append

        def done():
            self._weld_log_signal.emit('')
            self._weld_busy = False
            QTimer.singleShot(0, lambda: self._btn_eef_go.setEnabled(True))

        try:
            pose = self.worker.pose  # [X, Y, Z, Rx, Ry, Rz] — base 프레임, mm/deg

            # ZYX Euler → 회전 행렬 (FAIRINO 관례: Rz*Ry*Rx)
            rx = math.radians(pose[3])
            ry = math.radians(pose[4])
            rz = math.radians(pose[5])
            cr, sr = math.cos(rx), math.sin(rx)
            cp, sp = math.cos(ry), math.sin(ry)
            cy, sy = math.cos(rz), math.sin(rz)
            # R_base_from_eef  (column = EEF axis in base frame)
            R = [
                [cy*cp,  cy*sp*sr - sy*cr,  cy*sp*cr + sy*sr],
                [sy*cp,  sy*sp*sr + cy*cr,  sy*sp*cr - cy*sr],
                [-sp,    cp*sr,              cp*cr            ],
            ]
            dx_b = R[0][0]*dx + R[0][1]*dy + R[0][2]*dz
            dy_b = R[1][0]*dx + R[1][1]*dy + R[1][2]*dz
            dz_b = R[2][0]*dx + R[2][1]*dy + R[2][2]*dz

            target = [pose[0]+dx_b, pose[1]+dy_b, pose[2]+dz_b,
                      pose[3], pose[4], pose[5]]
            log(f'  현재: {[round(v,1) for v in pose[:3]]}')
            log(f'  목표: {[round(v,1) for v in target[:3]]}')

            self.worker._stop_sm()
            with self.worker.robot_lock:
                err = self.worker.robot.MoveL(desc_pos=target, tool=0, user=0, vel=float(vel))
            if err != 0:
                log(f'[ERROR] MoveL 실패 (err={err})')
                return
            self.worker._wait_motion_done(timeout=60)
            log('완료.')
        except Exception as e:
            log(f'[EXCEPTION] {e}')
        finally:
            done()

    def closeEvent(self, event):
        self.worker.shutdown()
        event.accept()


# ─────────────────────────────────────────────
if __name__ == '__main__':
    app = QApplication(sys.argv)
    worker = RobotWorker()
    win = MainWindow(worker)
    win.show()
    sys.exit(app.exec_())
