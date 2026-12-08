#!/bin/bash
# 采样器：给定时长内抓 /cmd_vel_safe，报告最后一条 linear.x / angular.z
source /opt/ros/humble/setup.bash
source ${WS_DIR:-$HOME/WS49_MobileRobot}/install/setup.bash
export LD_LIBRARY_PATH=/usr/local/lib/studica_drivers:/usr/local/lib/vmxpi:${LD_LIBRARY_PATH}

sample() {   # $1 = 采集秒数, $2 = 标签
  local dur="$1" tag="$2"
  local raw
  raw=$(timeout "$dur" ros2 topic echo /cmd_vel_safe 2>/dev/null)
  local lx az
  lx=$(echo "$raw" | grep -A1 'linear:' | grep 'x:' | tail -1 | awk '{print $2}')
  az=$(echo "$raw" | grep -A3 'angular:' | grep 'z:' | tail -1 | awk '{print $2}')
  printf '%-28s linear.x=%-8s angular.z=%s\n' "$tag" "${lx:-N/A}" "${az:-N/A}"
}

LOG=/tmp/wd_verify2.log
: > "$LOG"

python3 ${BIN_DIR:-$HOME/lidar_bridge}/cmd_vel_watchdog.py >> "$LOG" 2>&1 &
WD=$!
sleep 3.5
kill -0 $WD 2>/dev/null || { echo "启动失败"; cat "$LOG"; exit 1; }
echo "安全层 PID=$WD"
echo

echo "[A] 空闲 —— 期望 0.0"
sleep 1
sample 2 "  空闲状态"

echo
echo "[B] 持续发 0.15 —— 期望 0.15"
( for i in $(seq 1 30); do
    ros2 topic pub -1 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.15}}' >/dev/null 2>&1
    sleep 0.05
  done ) &
P=$!
sleep 0.4
sample 1 "  跟随中"
kill $P 2>/dev/null; wait $P 2>/dev/null

echo
echo "[C] 停发 1.0s（>0.4 超时）—— 期望 0.0"
sleep 1.0
sample 2 "  超时自停后"

echo
echo "[D] 再给速度，独立短采 —— 期望 0.15"
( for i in $(seq 1 20); do
    ros2 topic pub -1 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.15}}' >/dev/null 2>&1
    sleep 0.04
  done ) &
P2=$!
sleep 0.3
sample 1 "  TERM 前"
kill $P2 2>/dev/null; wait $P2 2>/dev/null

echo
echo "[E] 立刻 SIGTERM —— 退出前应补发零速"
kill -TERM $WD
sleep 1.5
if kill -0 $WD 2>/dev/null; then echo "  !!! 未退出"; else echo "  已退出"; fi
grep -E '收到信号|正在下发零速|零速指令已下发' "$LOG" | sed 's/^/  /'

echo
echo "[F] 退出后残留（期望全 0）"
sample 2 "  退出后"

wait $WD 2>/dev/null
echo
echo "--- 完整日志 ---"
cat "$LOG"
