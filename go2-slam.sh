#!/bin/bash
echo "=== Go2 SLAM 一键启动 (原生 Jazzy) ==="

# ==========================================
# 清理所有可能残留的 ROS2 进程
# ==========================================
cleanup_ros() {
    echo "🧹 清理残留进程..."
    # 先停 ROS2 启动器（防止子进程重启）
    pkill -f "ros2 launch" 2>/dev/null
    pkill -f "ros2 run" 2>/dev/null
    sleep 0.5
    # SLAM & 定位
    pkill -f "slam_toolbox" 2>/dev/null
    pkill -f "ekf_node" 2>/dev/null
    pkill -f "amcl" 2>/dev/null
    pkill -f "pointlio_mapping" 2>/dev/null
    pkill -f "cloud_map_to_2d" 2>/dev/null
    # Go2 驱动 & 控制
    pkill -f "go2_driver" 2>/dev/null
    pkill -f "go2_twist" 2>/dev/null
    pkill -f "go2_perception" 2>/dev/null
    pkill -f "twist_bridge" 2>/dev/null
    pkill -f "obstacle_range" 2>/dev/null
    pkill -f "pointcloud_to_laserscan" 2>/dev/null
    pkill -f "cloud_accumulation" 2>/dev/null
    pkill -f "lowstate_to_imu" 2>/dev/null
    pkill -f "footprint_to_link" 2>/dev/null
    # 模型 & 显示
    pkill -f "robot_state_publisher" 2>/dev/null
    pkill -f "joint_state_publisher" 2>/dev/null
    pkill -f "rviz2" 2>/dev/null
    # 键盘
    pkill -f "teleop_twist_keyboard" 2>/dev/null
    # Nav2 (导航脚本残留)
    pkill -f "planner_server" 2>/dev/null
    pkill -f "controller_server" 2>/dev/null
    pkill -f "bt_navigator" 2>/dev/null
    pkill -f "behavior_server" 2>/dev/null
    pkill -f "velocity_smoother" 2>/dev/null
    pkill -f "lifecycle_manager" 2>/dev/null
    pkill -f "waypoint_follower" 2>/dev/null
    pkill -f "map_server" 2>/dev/null
    # 清理 Docker 容器（如果有旧版残留）
    docker restart go2_slam 2>/dev/null
    # 重启 ROS2 daemon
    ros2 daemon stop 2>/dev/null
    sleep 1
    ros2 daemon start 2>/dev/null
    sleep 1
    echo "✅ 清理完成 ($(ps aux | grep -E 'go2_|slam_|rviz|ekf_|amcl|nav2|teleop|twist_bridge|pointcloud' | grep -v grep | wc -l) 个残留进程)"
}
cleanup_ros

# 配网卡
sudo ip addr add 192.168.123.100/24 dev enP7s7 2>/dev/null

# 参数解析 (任意位置)
SKIP_CONNECT=false
PLIO_MODE=false
for arg in "$@"; do
    [[ "$arg" == "--no-check" ]] && SKIP_CONNECT=true
    [[ "$arg" == "--plio" ]] && PLIO_MODE=true
done
ping -c1 -W1 192.168.123.161 >/dev/null 2>&1
if [ $? -ne 0 ]; then
    if $SKIP_CONNECT; then
        echo "⚠️  机器狗未连通，跳过检查继续启动..."
    else
        echo "❌ 机器狗未连通！请开机+插网线到 enP7s7"
        echo "   或添加 --no-check 跳过检查"
        exit 1
    fi
else
    echo "✅ 机器狗已连通"
fi

# 环境设置
# 写 CycloneDDS XML 到临时文件（避免 shell 转义问题）
mkdir -p "$HOME/.go2_logs"
CYCLONE_XML="$HOME/.go2_logs/cyclonedds_slam.xml"
cat > "$CYCLONE_XML" << 'CYCLONEEOF'
<CycloneDDS>
  <Domain>
    <General>
      <Interfaces>
        <NetworkInterface name="enP7s7"/>
      </Interfaces>
    </General>
    <Discovery>
      <MaxAutoParticipantIndex>120</MaxAutoParticipantIndex>
    </Discovery>
  </Domain>
</CycloneDDS>
CYCLONEEOF
export CYCLONEDDS_URI="file://$CYCLONE_XML"
echo "📡 CycloneDDS: $CYCLONE_XML (MaxAutoParticipantIndex=120)"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export DISPLAY=:1
source /opt/ros/jazzy/setup.bash
source /home/hjkc/pandamic/Maping_DEMO/install/setup.bash

# 启动 SLAM（后台）
if $PLIO_MODE; then
    echo "🚀 3D SLAM 模式 (Point-LIO, 替代 slam_toolbox)..."
    ros2 launch go2_core go2_start.launch.py use_slamtoolbox:=false use_plio:=true &
else
    echo "🚀 2D SLAM 模式 (slam_toolbox)..."
    ros2 launch go2_core go2_start.launch.py &
fi
SLAM_PID=$!
echo "   PID: $SLAM_PID"

sleep 8

# 启动键盘控制（新终端）
gnome-terminal -- bash -c "
export CYCLONEDDS_URI=\"file://$CYCLONE_XML\"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
source /opt/ros/jazzy/setup.bash
source /home/hjkc/pandamic/Maping_DEMO/install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.3 -p turn:=0.5
" 2>/dev/null || echo "⚠️  无桌面环境，手动开终端运行键盘控制"
echo ""
echo "   如 gnome-terminal 失败，手动运行:"
echo "   source /opt/ros/jazzy/setup.bash && source ~/pandamic/Maping_DEMO/install/setup.bash"
echo "   export CYCLONEDDS_URI=file://$CYCLONE_XML"
echo "   export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp"
echo "   ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.3 -p turn:=0.5"

echo ""
echo "=== 全就绪 ==="
echo "  RViz2 已启动"
echo "  键盘: i前进 ,后退 j左转 l右转 k停止"
if $PLIO_MODE; then
    echo "  3D 模式 Fixed Frame → map (Point-LIO 实时建图)"
    echo "  保存 3D 地图: ros2 run nav2_map_server map_saver_cli -f ~/go2_map_3d"
else
    echo "  2D 模式 Fixed Frame → base_footprint"
    echo "  (可选) 保存 posegraph 供 slam_toolbox 定位:"
    echo "   ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \"{filename: '/home/hjkc/go2_map_l2'}\""
fi
