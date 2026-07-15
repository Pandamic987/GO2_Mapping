#!/bin/bash
echo "=== Go2 SLAM 一键启动 ==="

# 清理旧进程：重启容器 + 重置 ROS2 daemon
echo "🧹 清理残留..."
docker restart go2_slam 2>/dev/null
sleep 3
docker exec go2_slam bash -c "ros2 daemon stop 2>/dev/null; ros2 daemon start 2>/dev/null; sleep 1" 2>/dev/null
echo "✅ 清理完成"

# 配网卡
sudo ip addr add 192.168.123.100/24 dev enP7s7 2>/dev/null

# 检查连通
ping -c1 -W1 192.168.123.161 >/dev/null 2>&1
if [ $? -ne 0 ]; then
    echo "❌ 机器狗未连通！请开机+插网线到 enP7s7"
    exit 1
fi
echo "✅ 机器狗已连通"

# 允许 X11
xhost +local:docker 2>/dev/null

# 写容器内启动脚本
docker exec go2_slam bash -c 'cat > /tmp/go.sh << GOEOF
export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"enP7s7\"/></Interfaces></General></Domain></CycloneDDS>"
. /opt/ros/humble/setup.bash
. /home/ros/go2_ws/install/setup.bash
ros2 launch go2_core go2_start.launch.py
GOEOF'

# 启动 SLAM（后台）
docker exec -e DISPLAY=:1 -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp go2_slam bash /tmp/go.sh &
SLAM_PID=$!
echo "🚀 SLAM 已启动 (PID: $SLAM_PID)"

sleep 8

# 启动键盘控制（新终端）
gnome-terminal -- bash -c "
docker exec -it go2_slam bash -c '
export CYCLONEDDS_URI=\"<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\\\"enP7s7\\\"/></Interfaces></General></Domain></CycloneDDS>\"
. /opt/ros/humble/setup.bash
. /home/ros/go2_ws/install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.3 -p turn:=0.5
'
" 2>/dev/null || echo "⚠️  无桌面环境，手动开终端运行键盘控制"

echo ""
echo "=== 全就绪 ==="
echo "  RViz2 已启动"
echo "  键盘: i前进 ,后退 j左转 l右转 k停止"
echo "  Fixed Frame → base_footprint"
