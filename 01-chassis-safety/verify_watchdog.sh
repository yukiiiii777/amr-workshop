#!/bin/bash
# 安全层静态验证：超时自停 + 信号退出补发零速
# 全程不发非零速度给底盘以外的任何东西，车必须垫起或空转

source /opt/ros/humble/setup.bash
source ${WS_DIR:-$HOME/WS49_MobileRobot}/install/setup.bash
export LD_LIBRARY_PATH=/usr/local/lib/studica_drivers:/usr/local/lib/vmxpi:${LD_LIBRARY_PATH}

LOG=/tmp/wd_verify.log
: > "$LOG"

echo "########## 启动安全层"
python3 ${BIN_DIR:-$HOME/lidar_bridge}/cmd_vel_watchdog.py >> "$LOG" 2>&1 &
WD_PID=$!
sleep 4

if ! kill -0 $WD_PID 2>/dev/null; then
  echo "!!! 安全层启动失败，日志："
  cat "$LOG"
  exit 1
fi
echo "安全层 PID=$WD_PID 存活"

snapshot() {
  timeout 2 ros2 topic echo /cmd_vel_safe --once 2>/dev/null \
    | awk '/linear:/{f=1} f&&/x:/{print "linear.x = "$2; f=0} /angular:/{g=1} g&&/z:/{print "angular.z = "$2; g=0}'
}

echo
echo "########## [1] 空闲 5 秒，应持续输出零"
sleep 5
echo "--- 观测 /cmd_vel_safe:"
snapshot

echo
echo "########## [2] 持续发 0.15 m/s，应原样透传"
( for i in $(seq 1 20); do
    ros2 topic pub -1 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.15}}' >/dev/null 2>&1
    sleep 0.05
  done ) &
PUB_PID=$!
sleep 1.0
echo "--- 观测 /cmd_vel_safe（期望 0.15）:"
snapshot
kill $PUB_PID 2>/dev/null
wait $PUB_PID 2>/dev/null

echo
echo "########## [3] 停止发布，等 1.2s（>0.4s 超时），应归零"
sleep 1.2
echo "--- 观测 /cmd_vel_safe（期望 0.0）:"
snapshot

echo
echo "########## [4] 再给一次速度，随后对安全层发 SIGTERM"
ros2 topic pub -1 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.15}}' >/dev/null 2>&1
sleep 0.3
echo "--- TERM 前观测（期望 0.15）:"
snapshot

echo "--- 发送 SIGTERM"
kill -TERM $WD_PID
sleep 1.5

if kill -0 $WD_PID 2>/dev/null; then
  echo "!!! 安全层未退出"
else
  echo "安全层已退出"
fi

echo
echo "########## [5] 安全层退出后，最后残留值应仍为 0"
timeout 3 ros2 topic echo /cmd_vel_safe 2>/dev/null | head -20 | grep -E 'x:|z:' | head -4

echo
echo "########## 安全层日志"
cat "$LOG"

wait $WD_PID 2>/dev/null
echo
echo "########## 验证结束"
