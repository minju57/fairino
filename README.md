# FAIRINO FR20 Robot Control

FR20 산업용 로봇을 위한 **웹 기반 제어 UI** + **3D FK 시각화**.
Fairino Python SDK (XML-RPC) 위에 동작하며, 브라우저에서 조그/포즈/시퀀스/3D 뷰어를 제공합니다.

> FR3도 동일한 SDK를 사용하지만, 이 프로젝트는 FR20 기준으로 구성되어 있습니다.
> URDF/메시, HOME 자세, 조인트 리밋 등이 FR20에 맞춰져 있습니다.

---

## 빠른 시작

```bash
# 1. conda 환경
conda env create -f environment.yml
conda activate fairino

# 2. 네트워크 (USB 이더넷 → 로봇)
#    로봇 IP: 192.168.58.2 / PC: 192.168.58.1/24
sudo nmcli connection up fairino-robot
ping 192.168.58.2

# 3. 서버 실행
cd fairino-python-sdk/linux/web_ui
python server.py

# 4. 브라우저 접속
#    http://<PC_IP>:8090
```

서버 시작 시 자동으로:
- `Robot.RPC` XML-RPC 연결 (포트 20003)
- `RobotEnable(1)` 서보 활성화
- 조인트 소프트 리밋 확인 (HOME 자세 위반 경고)
- HTTP 서버 (`:8090`) + WebSocket (`:8765`) 기동

---

## 네트워크 설정

| 인터페이스 | 용도 |
|---|---|
| `wlp0s20f3` | Wi-Fi (인터넷) |
| `enp131s0` | 유선 LAN (인터넷) |
| `enxc8a362e1fc69` | USB 이더넷 → 로봇 (고정 IP) |

### USB 이더넷 고정 IP (최초 1회)
```bash
sudo nmcli connection add \
    type ethernet \
    con-name "fairino-robot" \
    ifname enxc8a362e1fc69 \
    ipv4.method manual \
    ipv4.addresses 192.168.58.1/24 \
    ipv4.gateway "" \
    connection.autoconnect yes
```

### 임시 설정 (재부팅 시 초기화)
```bash
sudo ip addr add 192.168.58.1/24 dev enxc8a362e1fc69
sudo ip link set enxc8a362e1fc69 up
```

---

## Web UI 탭 구성

### STATUS
- 실시간 조인트 각도 / TCP Pose (20Hz)
- IDLE / BUSY 상태 배지

### JOG
- **Joint Jog** — 축별 +/- 스텝 이동 (MoveJ)
- **Cartesian Jog** — XYZ / RxRyRz 방향 스텝 이동 (MoveL)
- **Gripper** — Open / Close / Position 제어
- Step, Vel, OVL 파라미터 조절 가능

### POSE
- 현재 자세 저장 (이름 지정)
- 저장된 포즈로 MoveJ / MoveL 이동
- Vel, OVL 파라미터 조절

### SEQUENCE
- **시퀀스 빌더** — Pose, Move(상대), Gripper, Wait 스텝 조합
- **CSV Import** — `_J` (MoveJ) + `_L` (MoveL) 두 시퀀스 자동 생성
- **저장된 시퀀스 실행** — HOME → 순차 실행, SIM / REAL 모드
- **3D Preview** — 저장된 시퀀스의 [3D] 버튼으로 클라이언트 측 애니메이션 (서버 모드 무관)
- **IK Preview** — 목표 TCP 입력 → 서버 IK → Ghost 로봇 오버레이

### 3D Robot Viewer
- **Three.js** 기반 FK 시각화 (STL 메시)
- SIM / LIVE / HOME 모드 전환
- 조인트 슬라이더 직접 조작 (SIM 모드)
- 시퀀스 재생 컨트롤 (Play / Pause / Stop / Prev / Next / Speed)
- Ghost 로봇 (IK preview 결과 반투명 오버레이)

### TRACE
- TCP Position / Orientation 실시간 차트

---

## 주요 파라미터

| 파라미터 | 설명 | 기본값 |
|---|---|---|
| `Vel` | 명령 속도 (%) | 5 |
| `OVL` | 글로벌 속도 배율 (%). 실제 속도 = Vel × OVL | 30 |
| `HOME_DEG` | 홈 자세 (deg) | `[0, -90, 125, -125, -90, 0]` |
| `MAX_VEL` | 속도 상한 (%) | 20 |
| `TELEM_HZ` | 텔레메트리 주기 | 20 |

---

## SDK 참고 — MoveJ vs MoveL

| | MoveJ | MoveL |
|---|---|---|
| 보간 | 조인트 공간 | 카테시안 공간 (직선) |
| TCP 경로 | 곡선 (예측 불가) | 직선 |
| IK | 불필요 | 필요 (`joint_pos` 전달 권장) |
| 용도 | 빠른 이동, 장애물 없을 때 | 직선 작업 (용접, 도포 등) |

> **MoveL에 `joint_pos` 전달 필수**: 기본값 `[0,0,0,0,0,0]`이면 SDK 내부에서 IK를 호출하고, 실패 시 `ret=14` 에러 발생.
> 현재 코드에서는 모든 MoveL 호출에 실제 조인트 값을 전달합니다.

---

## 파일 구조

```
.
├── gui_control.py                  # (legacy) PyQt5 GUI — FR3/FR20 직접 제어
├── fairino_viewer.py               # HDF5 에피소드 뷰어
├── spacemouse_control.py           # SpaceMouse 텔레옵
├── moveit_bridge.py                # MoveIt2 소켓 브릿지
├── environment.yml                 # Conda 환경
├── Dockerfile.fairino              # MoveIt2 Docker 이미지
├── docker-compose.fairino.yml
├── start_fairino.sh
│
├── fairino-python-sdk/             # (gitignored, third-party)
│   └── linux/
│       ├── fairino/Robot.py        # SDK 본체 (XML-RPC)
│       └── web_ui/                 # ★ Web Control UI (tracked)
│           ├── server.py           # Python 백엔드 (HTTP + WebSocket)
│           ├── index.html          # 메인 페이지
│           ├── app.js              # 프론트엔드 로직
│           ├── viewer3d.js         # 3D FK 뷰어 (Three.js ES module)
│           ├── style.css           # 스타일
│           ├── mujoco_adapter.py   # MuJoCo SIM 어댑터
│           ├── fr20.urdf           # FR20 URDF
│           └── meshes/             # STL 메시 (7개 링크)
│
└── data/                           # (gitignored) 녹화 데이터
```

---

## 트러블슈팅

| 증상 | 원인 | 해결 |
|---|---|---|
| 로봇 안 움직임 (무한 대기) | OVL이 1%로 설정됨 (브라우저 캐시) | Ctrl+Shift+R로 캐시 클리어, OVL 확인 |
| MoveL ret=14 | SDK 내부 IK 실패 (joint_pos 미전달) | 코드에서 이미 해결됨 |
| MoveJ ret=32 (joint over limit) | 티치펜던트 소프트 리밋 설정 오류 | 티치펜던트에서 J3 등 리밋 확인 |
| CNDE 연결 실패 (포트 20005) | 컨트롤러 설정 또는 펌웨어 | XML-RPC(20003)는 정상 동작, `is_connect=True` 강제 설정으로 우회 |
| PTP joint command overrun | 이전 에러 상태 잔존 | `ResetAllError()` 자동 호출됨 (매 동작 전) |
