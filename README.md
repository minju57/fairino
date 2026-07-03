# FAIRINO FR3 Robot — OPR Setup Guide

## 목차
1. [환경 구성 (Conda)](#0-환경-구성-conda)
2. [네트워크 설정](#1-네트워크-설정)
3. [로봇 직접 연결 (USB 이더넷)](#2-로봇-직접-연결-usb-이더넷)
4. [Docker / MoveIt2 설정](#3-docker--moveit2-설정)
5. [GUI 사용법 (`gui_control.py`)](#4-gui-사용법-gui_controlpy)
6. [HDF5 뷰어 (`fairino_viewer.py`)](#5-hdf5-뷰어-fairino_viewerpy)
7. [파일 구조](#6-파일-구조)

---

## 0. 환경 구성 (Conda)

```bash
# 레포 클론
git clone https://github.com/minju57/fairino.git
cd fairino

# conda 환경 생성
conda env create -f environment.yml

# 환경 활성화
conda activate fairino
```

---

## 1. 네트워크 설정

### 현재 인터페이스 구조
| 인터페이스 | 용도 | 비고 |
|---|---|---|
| `wlp0s20f3` | Wi-Fi (인터넷) | 평소 사용 중 |
| `enp131s0` | 유선 LAN (인터넷) | 랜선 물리적 연결 필요 |
| `enxc8a362e1fc69` | USB 이더넷 (로봇) | 고정 IP 필요 |

### 2-A. 유선 LAN 인터넷 복구 (`enp131s0`)
케이블이 빠져 있으면 `NO-CARRIER` 상태. 케이블 꽂은 후:
```bash
nmcli device status            # enp131s0 상태 확인
nmcli connection up "Wired connection 1"   # 또는 해당 커넥션 이름
```

---

## 2. 로봇 직접 연결 (USB 이더넷)

로봇(FR3) 기본 IP: **192.168.58.2**
PC USB 이더넷 어댑터에 **192.168.58.1/24** 고정 IP 설정 필요.

### 영구 설정 (NetworkManager)
```bash
# 기존 자동 커넥션 확인
nmcli connection show

# 새 고정 IP 커넥션 생성 (인터페이스 이름 확인 후 교체)
sudo nmcli connection add \
    type ethernet \
    con-name "fairino-robot" \
    ifname enxc8a362e1fc69 \
    ipv4.method manual \
    ipv4.addresses 192.168.58.1/24 \
    ipv4.gateway "" \
    connection.autoconnect yes

# 적용
sudo nmcli connection up fairino-robot

# 확인
ip addr show enxc8a362e1fc69
ping 192.168.58.2
```

### 매번 임시 설정 (재부팅 시 초기화)
```bash
sudo ip addr add 192.168.58.1/24 dev enxc8a362e1fc69
sudo ip link set enxc8a362e1fc69 up
```

### 연결 확인
```bash
ping 192.168.58.2        # 로봇 응답 확인
```

---

## 3. Docker / MoveIt2 설정

### 구성 요소
| 파일 | 설명 |
|---|---|
| `Dockerfile.fairino` | fairino-moveit 이미지 빌드 |
| `docker-compose.fairino.yml` | 컨테이너 실행 설정 |
| `start_fairino.sh` | 컨테이너 내부 시작 스크립트 |
| `moveit_bridge.py` | MoveIt2 ↔ GUI 소켓 브릿지 (포트 9999) |

### 이미지 빌드
```bash
cd fairino-python-sdk/linux

docker build \
    -f Dockerfile.fairino \
    -t fairino-moveit:latest \
    .
```
> `slam-humble:latest` 베이스 이미지 필요.
> 내부에서 `frcobot_ros2` 소스를 클론하고 `fairino3_v6_moveit2_config`만 빌드함.

### 컨테이너 실행
```bash
docker compose -f docker-compose.fairino.yml up
```
- `network_mode: host` → 호스트와 포트 9999로 직접 통신
- `ROS_DOMAIN_ID=42` → SLAM(ID=0)과 DDS 격리
- 컨테이너 시작 시 `start_fairino.sh` 자동 실행:
  1. `move_group` 기동 (fake hardware, rviz 없음)
  2. move_group 준비 대기 (최대 90초)
  3. `moveit_bridge.py` 기동 (포트 9999)

### 종료
```bash
docker compose -f docker-compose.fairino.yml down
```

---

## 4. GUI 사용법 (`gui_control.py`)

### 실행
```bash
cd fairino-python-sdk/linux
python3 gui_control.py
```

### 탭 구성

#### STATUS 탭
- 실시간 관절 각도 / TCP Pose 표시 (20Hz 폴링)
- 모션 완료 상태 표시

#### WELD LINE 탭
로봇 용접 경로 직선 이동 (`MoveL`)

**직선 이동 (MoveL)**
- 시작점 / 끝점 TCP 좌표 입력
- Vel%, Acc% 설정
- `Go (MoveL)` 버튼 → 실행 중 비활성화, 완료 후 자동 재활성화

**용접 실행**
- 시작점 ~ 끝점 사이를 지정 Vel로 이동하며 용접
- `Weld Execute` 버튼 → 실행 중 비활성화, 완료 후 자동 재활성화

**EEF 상대 이동 (EEF Delta Motion)**
현재 TCP 자세 기준으로 EEF 좌표계 방향으로 상대 이동:
- dX / dY / dZ (mm) 입력 → EEF 로컬 프레임 기준 변위
- Vel% 설정
- `Go` 버튼 클릭

내부 동작:
```
ZYX 오일러 → 회전행렬 R
[dx_b, dy_b, dz_b] = R @ [dx, dy, dz]   # 베이스 프레임 변위
target = current_pose + [dx_b, dy_b, dz_b, 0, 0, 0]
robot.MoveL(target, vel%, acc%)
```

#### RECORD 탭
관절/TCP 데이터를 HDF5 파일로 기록

**설정**
- 저장 디렉토리 선택 (Browse 버튼)
- 샘플링 Hz 설정 (기본 50Hz)

**녹화**
- `Record` 버튼 → 50Hz로 데이터 수집 시작
- `Stop` 버튼 → 수집 중단 + HDF5 저장

**저장 형식** (`episode_N.hdf5`)
```
/timestamp   (T,)     — 경과 시간 (초)
/q_pos       (T, 6)   — 관절 각도 (deg)
/tcp_pose    (T, 6)   — TCP [x,y,z,rx,ry,rz] (mm, deg)
/q_vel       (T, 6)   — 관절 속도 (deg/s)
```

> 50Hz 달성을 위해 상태 캐시(`worker.joints`)가 아닌 로봇 API를 직접 호출함.

---

## 5. HDF5 뷰어 (`fairino_viewer.py`)

### 실행
```bash
cd fairino-python-sdk/linux

# 기본 (~/fairino_records/ 디렉토리)
python3 fairino_viewer.py

# 디렉토리 지정
python3 fairino_viewer.py --dir /path/to/records

# 특정 에피소드만 표시 (인덱스)
python3 fairino_viewer.py 0 1 3
```
→ 브라우저에서 `http://localhost:8082` 접속

### 신호 모드
| 모드 | 설명 |
|---|---|
| Joint POS | 관절 각도 (deg) |
| Joint VEL | 관절 속도 (deg/s) |
| TCP Δ POS (mm) | TCP XYZ — 시작점 기준 상대 변위 (mm) |
| TCP VEL (mm/s) | TCP XYZ 속도 (실제 타임스탬프 차분) |
| TCP Abs | TCP 절대 좌표 XYZ (mm) |

### 통계 정보
- 관절 속도 표준편차 / 최대값
- TCP XYZ 피크-투-피크 (mm)
- 에피소드 목록 사이드바: 속도 표준편차 기준 색상 (녹색/주황/빨강)

---

## 6. 파일 구조

```
fairino-python-sdk/linux/
├── gui_control.py          # 메인 GUI (PyQt5)
├── fairino_viewer.py       # HDF5 뷰어 (Plotly, HTTP 서버)
├── moveit_bridge.py        # MoveIt2 소켓 브릿지 (포트 9999)
├── Dockerfile.fairino      # fairino-moveit 이미지 빌드
├── docker-compose.fairino.yml
├── start_fairino.sh        # 컨테이너 시작 스크립트
└── README_OPR.md           # 상세 문서
```

---

## 빠른 시작 체크리스트

```
[ ] conda activate fairino
[ ] 로봇 전원 ON
[ ] USB 이더넷 어댑터 연결
[ ] sudo nmcli connection up fairino-robot   (또는 임시 ip addr add)
[ ] ping 192.168.58.2  →  응답 확인
[ ] cd fairino-python-sdk/linux
[ ] python3 gui_control.py
```

MoveIt2 시뮬레이션만 사용 시:
```
[ ] cd fairino-python-sdk/linux
[ ] docker compose -f docker-compose.fairino.yml up
[ ] (브릿지 포트 9999 대기 확인 후 GUI 사용)
```
