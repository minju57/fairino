#!/bin/bash
# Docker 내부 실행 스크립트: move_group(fake hardware) → moveit_bridge.py 순서로 기동
set -e

source /opt/ros/humble/setup.bash
source /ros2_ws/install/setup.bash

echo "[start_fairino] ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}"

# ── 1. move_group 기동 (fake hardware, rviz 없음) ────────────────────────────
echo "[start_fairino] move_group 시작 (fairino3_v6_moveit2_config, fake hardware)..."

# use_rviz 인자 지원 여부 확인 후 기동
if ros2 launch fairino3_v6_moveit2_config move_group.launch.py --show-args 2>/dev/null | grep -q "use_rviz"; then
    ros2 launch fairino3_v6_moveit2_config move_group.launch.py \
        use_fake_hardware:=true \
        use_rviz:=false \
        &
else
    ros2 launch fairino3_v6_moveit2_config move_group.launch.py \
        use_fake_hardware:=true \
        &
fi
MOVEIT_PID=$!

# ── 2. move_group 준비 대기 (최대 90초) ────────────────────────────────────
echo "[start_fairino] move_group 준비 대기 중..."
WAITED=0
until ros2 node list 2>/dev/null | grep -q "/move_group"; do
    sleep 2
    WAITED=$((WAITED + 2))
    if [ $WAITED -ge 90 ]; then
        echo "[start_fairino] move_group 90초 안에 기동되지 않음 — 종료"
        kill $MOVEIT_PID 2>/dev/null || true
        exit 1
    fi
    echo "[start_fairino]   대기 중... (${WAITED}s)"
done
echo "[start_fairino] move_group 준비 완료 (${WAITED}s)"

# ── 3. bridge 기동 ────────────────────────────────────────────────────────
echo "[start_fairino] moveit_bridge.py 시작 (포트 9999)..."
python3 /ros2_ws/moveit_bridge.py

# move_group 정리
kill $MOVEIT_PID 2>/dev/null || true
