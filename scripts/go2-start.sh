#!/bin/bash
# ========================================
# 宇树 Go2 一键启动脚本
# ========================================

echo "=== 配置机器人网卡 ==="
sudo ip addr add 192.168.123.100/24 dev enP7s7 2>/dev/null
echo "  网卡: enP7s7 → 192.168.123.100"

echo ""
echo "=== 检查连通性 ==="
ping -c 1 -W 1 192.168.123.161 > /dev/null 2>&1
if [ $? -eq 0 ]; then
    echo "  ✅ 机器狗已连通 (192.168.123.161)"
else
    echo "  ❌ 机器狗未连通，请检查："
    echo "     1. 狗是否开机"
    echo "     2. 网线是否插对 (enP7s7)"
    echo "     3. 运行: sudo ip addr add 192.168.123.100/24 dev enP7s7"
    exit 1
fi

echo ""
echo "=== 检查容器 ==="
docker ps | grep -q go2_slam
if [ $? -ne 0 ]; then
    echo "  ❌ 容器 go2_slam 未运行，请创建："
    echo "     docker run -d --name go2_slam \\"
    echo "       -v /tmp/.X11-unix:/tmp/.X11-unix \\"
    echo "       -v /home/hjkc/unitree/unitree_ros2:/workspace \\"
    echo "       -v /home/hjkc/pandamic/Maping_DEMO:/home/ros/go2_ws \\"
    echo "       -e DISPLAY=:1 --network host \\"
    echo "       unitree_ros2:humble tail -f /dev/null"
    exit 1
fi
echo "  ✅ 容器运行中"

echo ""
echo "=== 启动 SLAM + RViz2 ==="
xhost +local:docker 2>/dev/null
docker exec -e DISPLAY=:1 \
    -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    -e CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"enP7s7\"/></Interfaces></General></Domain></CycloneDDS>" \
    go2_slam bash -c '. /opt/ros/humble/setup.bash && . /home/ros/go2_ws/install/setup.bash && ros2 launch go2_core go2_start.launch.py'

echo ""
echo "=== 启动完成 ==="
echo "  键盘控制: docker exec -it go2_slam bash"
echo "             . /opt/ros/humble/setup.bash && . /home/ros/go2_ws/install/setup.bash"
echo "             ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.3 -p turn:=0.5"
echo ""
echo "  常用话题:"
echo "    ros2 topic list          # 查看所有话题"
echo "    ros2 topic hz /scan      # 激光频率"
echo "    ros2 topic hz /odom      # 里程计频率"
echo ""
echo "  RViz2: Global Options → Fixed Frame = base_footprint"
