#!/bin/bash
# 停止 AS2 导航（A/B 两种模式都清理）
set -u
PW="${AS2_SUDO_PW:-123}"
D() { echo "$PW" | sudo -S docker "$@" 2>/dev/null; }
NAV=/home/unitree/ros2_ws/as2_nav
LOG=$NAV/data/logs

echo "== 发零速度 =="
python3 - <<'PY' 2>/dev/null
import socket, struct, time
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
for _ in range(40):
    s.sendto(struct.pack('fff?3x', 0.0, 0.0, 0.0, False), ('127.0.0.1', 9998)); time.sleep(0.02)
PY

echo "== 停止节点 =="
pkill -x sport_raw_bridg 2>/dev/null
D exec -u 0 as2_slam bash -c '
pkill -9 -f "ros2 launch as2_[b]ringup"
pkill -9 -f "static_transform[_]publisher"
pkill -9 -f "lidar_localization[_]node"
pkill -9 -f "start_lifecycle[_]node"
pkill -9 -f "global_localization[_]node"
pkill -9 -f "as2_cloud[_]filter"; pkill -9 -f "as2_scan[_]cloud[_]filter"
pkill -9 -f "as2_localization[_]bridge"
pkill -9 -f "/relocation[_]node"
pkill -9 -f "as2_pose[_]relay"
pkill -9 -f "pct_planner/planner[_]node"
pkill -9 -f "as2_pct_path[_]relay"
pkill -9 -f "scan_planner/scan_planner[_]node"
pkill -9 -f "scan_planner/closed_loop[_]controller"
pkill -9 -f "as2_cmd_vel[_]udp"
pkill -9 -f "as2_hmi/hmi[_]server"
' >/dev/null 2>&1
echo "   已停止（A/B 模式全部节点）"
