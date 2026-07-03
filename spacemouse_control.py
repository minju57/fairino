"""
SpaceMouse 모듈 — gui_control.py 에서 임포트해서 사용.
standalone 실행 시 간단한 연결 테스트만 수행.
"""

import threading
import time
from collections import namedtuple

import numpy as np

# ──────────────────────────────────────────────────────────
# 파라미터 (보수적 설정)
# ──────────────────────────────────────────────────────────
SERVO_HZ    = 125
SERVO_DT    = 1.0 / SERVO_HZ   # 0.008 s

TRANS_SCALE = 0.15   # 최대 ±0.15 mm/cycle → 약 18 mm/s
ROT_SCALE   = 0.08   # 최대 ±0.08 deg/cycle → 약 10 deg/s
TRANS_DEADZONE = 0.25   # X,Y,Z 병진 데드존
ROT_DEADZONE   = 0.60   # Rx,Ry,Rz 회전 데드존 (크로스토크 억제)

# SpaceMouse 축 → 로봇 베이스 프레임 축 인덱스/부호
# GUI Cartesian Jog 버튼과 완전히 동일한 [X, Y, Z, Rx, Ry, Rz] 매핑
# 방향이 반대면 해당 부호를 +1.0 ↔ -1.0 으로 바꾸세요
AXIS_MAP = {
    'tx': (0, +1.0),   # 마우스 x → 베이스 X
    'ty': (1, +1.0),   # 마우스 y → 베이스 Y
    'tz': (2, +1.0),   # 마우스 z → 베이스 Z
    'rx': (3, +1.0),   # 마우스 roll  → Rx
    'ry': (4, +1.0),   # 마우스 pitch → Ry
    'rz': (5, +1.0),   # 마우스 yaw   → Rz
}

SpaceMouseState = namedtuple(
    'SpaceMouseState', ['tx', 'ty', 'tz', 'rx', 'ry', 'rz', 'buttons']
)


# ──────────────────────────────────────────────────────────
class SpaceMouse:
    """SpaceMouse 값을 백그라운드 스레드에서 읽어 내부 상태로 유지."""

    def __init__(self, trans_deadzone: float = TRANS_DEADZONE,
                 rot_deadzone: float = ROT_DEADZONE, poll_hz: float = 200.0):
        self.trans_deadzone = trans_deadzone
        self.rot_deadzone   = rot_deadzone
        self._poll_dt = 1.0 / poll_hz
        self.tx = self.ty = self.tz = 0.0
        self.rx = self.ry = self.rz = 0.0
        self.buttons = [False, False]
        self._lock = threading.Lock()
        self._running = False
        self._device = None

    def _dz(self, v: float, dz: float) -> float:
        return 0.0 if abs(v) < dz else (v - dz * np.sign(v)) / (1.0 - dz)

    def open(self) -> bool:
        try:
            import pyspacemouse
            self._device = pyspacemouse.open()
            if self._device is None:
                print('[SpaceMouse] 장치를 찾을 수 없습니다.')
                return False
            print('[SpaceMouse] 연결 성공.')
            return True
        except Exception as e:
            print(f'[SpaceMouse] open() 실패: {e}')
            return False

    def run(self) -> None:
        if not self.open():
            return
        self._running = True
        try:
            while self._running:
                t0 = time.perf_counter()
                state = self._device.read()
                if state is not None:
                    btns = list(state.buttons) if hasattr(state, 'buttons') else []
                    with self._lock:
                        self.tx = self._dz(state.x,     self.trans_deadzone)
                        self.ty = self._dz(state.y,     self.trans_deadzone)
                        self.tz = self._dz(state.z,     self.trans_deadzone)
                        self.rx = self._dz(state.roll,  self.rot_deadzone)
                        self.ry = self._dz(state.pitch, self.rot_deadzone)
                        self.rz = self._dz(state.yaw,   self.rot_deadzone)
                        self.buttons = [bool(btns[0]) if len(btns) > 0 else False,
                                        bool(btns[1]) if len(btns) > 1 else False]
                sleep = self._poll_dt - (time.perf_counter() - t0)
                if sleep > 0:
                    time.sleep(sleep)
        except Exception as e:
            print(f'[SpaceMouse] 폴링 오류: {e}')
        finally:
            self._running = False

    def stop(self):
        self._running = False

    def get_state(self) -> SpaceMouseState:
        with self._lock:
            return SpaceMouseState(self.tx, self.ty, self.tz,
                                   self.rx, self.ry, self.rz,
                                   list(self.buttons))


# ──────────────────────────────────────────────────────────
class SpaceMouseController:
    """
    SpaceMouse → ServoCart(mode=1, 베이스 프레임 증분) 서보 루프.
    robot_lock 을 RobotWorker 와 공유해 xmlrpc 충돌 방지.
    """

    def __init__(self, robot, robot_lock: threading.Lock, sm: SpaceMouse):
        self.robot      = robot
        self.robot_lock = robot_lock
        self.sm         = sm

        self._active  = False
        self._running = True
        self._lock    = threading.Lock()

        self._prev_btn_l = False
        self._prev_btn_r = False

        self._vel_scale  = 1.0             # 속도 배율 (GUI 슬라이더 연동)
        self._current_delta = [0.0] * 6   # 현재 ServoCart에 보내는 명령값

        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    # ── 외부 인터페이스 ──────────────────────────────
    @property
    def active(self) -> bool:
        return self._active

    @property
    def current_delta(self) -> list:
        """현재 ServoCart에 보내고 있는 명령값 [X,Y,Z,Rx,Ry,Rz]."""
        with self._lock:
            return list(self._current_delta)

    def set_active(self, state: bool):
        with self._lock:
            self._active = state

    def set_vel_scale(self, scale: float):
        """속도 배율 설정. GUI 슬라이더 값 / 10.0 으로 호출."""
        with self._lock:
            self._vel_scale = max(0.01, scale)

    def toggle(self):
        with self._lock:
            self._active = not self._active
        print(f'[SpaceMouse] 서보 {"ON" if self._active else "OFF"}')

    def shutdown(self):
        self._active = False
        self._running = False
        self._thread.join(timeout=1.0)

    # ── 서보 루프 ────────────────────────────────────
    def _loop(self):
        in_servo = False

        while self._running:
            t0 = time.perf_counter()
            sm_state = self.sm.get_state()

            # 버튼 엣지 감지 (3D마우스 버튼으로도 ON/OFF 가능)
            btn_l, btn_r = sm_state.buttons[0], sm_state.buttons[1]
            if btn_l and not self._prev_btn_l:
                self.toggle()
            if btn_r and not self._prev_btn_r:
                self.set_active(False)
                with self.robot_lock:
                    self.robot.StopMotion()
                print('[SpaceMouse] 버튼으로 정지')
            self._prev_btn_l = btn_l
            self._prev_btn_r = btn_r

            active = self._active

            # 서보 세션 열기/닫기
            if active and not in_servo:
                with self.robot_lock:
                    self.robot.ServoMoveStart()
                in_servo = True

            elif not active and in_servo:
                with self.robot_lock:
                    self.robot.ServoMoveEnd()
                in_servo = False

            if active:
                delta  = self._to_delta(sm_state)
                with self._lock:
                    self._current_delta = list(delta)
                exaxis = [0.0, 0.0, 0.0, 0.0]
                with self.robot_lock:
                    self.robot.ServoCart(
                        mode=1,           # 베이스 프레임 증분
                        desc_pos=delta,
                        exaxis=exaxis,
                        cmdT=SERVO_DT,
                    )
            else:
                with self._lock:
                    self._current_delta = [0.0] * 6

            sleep = SERVO_DT - (time.perf_counter() - t0)
            if sleep > 0:
                time.sleep(sleep)

        if in_servo:
            with self.robot_lock:
                self.robot.ServoMoveEnd()

    def _to_delta(self, s: SpaceMouseState) -> list:
        vals = {'tx': s.tx, 'ty': s.ty, 'tz': s.tz,
                'rx': s.rx, 'ry': s.ry, 'rz': s.rz}
        with self._lock:
            vel = self._vel_scale
        delta = [0.0] * 6
        for key, (idx, sign) in AXIS_MAP.items():
            scale = TRANS_SCALE if idx < 3 else ROT_SCALE
            delta[idx] += sign * vals[key] * scale * vel
        return delta


# ──────────────────────────────────────────────────────────
if __name__ == '__main__':
    print('SpaceMouse 연결 테스트 (Ctrl+C 로 종료)')
    sm = SpaceMouse()
    t = threading.Thread(target=sm.run, daemon=True)
    t.start()
    time.sleep(0.5)
    if not sm._running:
        print('장치 연결 실패.')
    else:
        try:
            while True:
                s = sm.get_state()
                print(f'\rT=({s.tx:+.3f},{s.ty:+.3f},{s.tz:+.3f}) '
                      f'R=({s.rx:+.3f},{s.ry:+.3f},{s.rz:+.3f}) '
                      f'BTN={s.buttons}   ', end='')
                time.sleep(0.1)
        except KeyboardInterrupt:
            sm.stop()
