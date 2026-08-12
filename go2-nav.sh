#!/bin/bash
echo "=== Go2 自动导航启动 (原生 ROS2 Jazzy) ==="

# 日志目录
LOG_DIR="$HOME/.go2_logs"
mkdir -p "$LOG_DIR"
TIMESTAMP=$(date +%Y%m%d_%H%M%S)
NAV_LOG="$LOG_DIR/nav_${TIMESTAMP}.log"
echo "📝 日志: $NAV_LOG"

# 检查参数
MAP_FILE="${1:-$HOME/go2_map.yaml}"
if [ ! -f "$MAP_FILE" ]; then
    echo "❌ 地图文件不存在: $MAP_FILE"
    echo "   请先建图并保存: ros2 run nav2_map_server map_saver_cli -f ~/go2_map"
    exit 1
fi
echo "📍 地图: $MAP_FILE"

# ==========================================
# 清理所有可能残留的 ROS2 进程
# ==========================================
cleanup_ros() {
    echo "🧹 清理残留进程..."
    # 先停 ROS2 启动器（防止子进程重启）
    pkill -f "ros2 launch" 2>/dev/null
    pkill -f "ros2 run" 2>/dev/null
    sleep 0.5
    # SLAM & 定位 (导航模式必须关 slam_toolbox)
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
    # Nav2 全套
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

# 配网卡 (Go2 通过 enP7s7 连接)
sudo ip addr add 192.168.123.100/24 dev enP7s7 2>/dev/null

# 检查连通（--no-check 可放在任意位置跳过检查）
SKIP_CONNECT=false
THREED_MODE=false
SLAM_MODE=false
for arg in "$@"; do
    [[ "$arg" == "--no-check" ]] && SKIP_CONNECT=true
    [[ "$arg" == "--3d" ]] && THREED_MODE=true
    [[ "$arg" == "--slam" ]] && SLAM_MODE=true
done

# slam_toolbox 定位模式: 需要 posegraph 地图 (建图时 serialize_map 保存)
if $SLAM_MODE; then
    MAP_BASE="${MAP_FILE%.*}"                      # 去扩展名
    MAP_BASE="${MAP_BASE/#\~/$HOME}"               # 展开 ~
    if [ ! -f "$MAP_BASE.posegraph" ]; then
        echo "❌ slam_toolbox 定位需要 posegraph 地图: $MAP_BASE.posegraph"
        echo "   请用 2D 建图 (go2-slam.sh) 后调用:"
        echo "   ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \"{filename: '$MAP_BASE'}\""
        exit 1
    fi
    echo "📍 posegraph: $MAP_BASE.posegraph"
fi
ping -c1 -W1 192.168.123.161 >/dev/null 2>&1
if [ $? -ne 0 ]; then
    if $SKIP_CONNECT; then
        echo "⚠️  机器狗未连通，跳过检查继续启动..."
    else
        echo "❌ 机器狗未连通！请开机+插网线到 enP7s7"
        echo "   bash ~/Desktop/go2-nav.sh ~/go2_map_l2.yaml --no-check  跳过检查"
        exit 1
    fi
else
    echo "✅ 机器狗已连通"
fi

# X11 检查
xhost +local: 2>/dev/null
export DISPLAY=:1
echo "🖥️  DISPLAY=$DISPLAY"
if ! timeout 2 rviz2 --help >/dev/null 2>&1 && ! which rviz2 >/dev/null 2>&1; then
    echo "❌ rviz2 不可用，请检查 ROS2 安装"
fi
# 测试 X11 连接
if ! timeout 1 xdpyinfo >/dev/null 2>&1; then
    echo "⚠️  X11 连接异常 (DISPLAY=$DISPLAY)，RViz 窗口可能无法打开"
fi

# 写 CycloneDDS XML 到临时文件（避免 shell 转义问题）
CYCLONE_XML="$LOG_DIR/cyclonedds_${TIMESTAMP}.xml"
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
source /opt/ros/jazzy/setup.bash
source /home/hjkc/pandamic/Maping_DEMO/install/setup.bash

# 启动导航（stderr 重定向到日志）
echo "🚀 启动导航 (日志: $NAV_LOG)..."
if $THREED_MODE; then
    echo "   🧊 3D 定位模式 (Point-LIO, 跳过 AMCL, 无需 2D Pose Estimate)"
    ros2 launch go2_navigation2 go2_nav2.launch.py map:="$MAP_FILE" localization:=plio >"$NAV_LOG" 2>&1 &
elif $SLAM_MODE; then
    echo "   🗺️  slam_toolbox 定位模式 (Karto, posegraph 扫描匹配)"
    ros2 launch go2_navigation2 go2_nav2.launch.py map:="$MAP_FILE" \
        localization:=slam map_posegraph:="$MAP_BASE" >"$NAV_LOG" 2>&1 &
else
    echo "   📍 2D 定位模式 (AMCL)"
    ros2 launch go2_navigation2 go2_nav2.launch.py map:="$MAP_FILE" >"$NAV_LOG" 2>&1 &
fi
NAV_PID=$!
echo "   PID: $NAV_PID"

# 等待并检查关键节点
echo "⏳ 等待节点启动..."
sleep 5
echo ""
echo "📊 启动状态 (前 5 秒日志):"
head -30 "$NAV_LOG" 2>/dev/null
echo "   ... (完整日志: $NAV_LOG)"

sleep 5
echo ""
echo "=== 导航就绪 ==="
echo "  查看完整日志: tail -f $NAV_LOG"
if $THREED_MODE; then
    echo "  RViz2 中操作 (3D 定位, Point-LIO 已自动对齐):"
    echo "    1. 点击 '2D Goal Pose' → 在地图上标记目标位置+朝向"
    echo "    2. 机器人将自动规划路径并导航"
elif $SLAM_MODE; then
    echo "  RViz2 中操作 (slam_toolbox 定位):"
    echo "    1. 点击 '2D Pose Estimate' → 在 posegraph 地图上对齐初始位姿"
    echo "    2. 点击 '2D Goal Pose' → 标记目标，机器人自动导航"
else
    echo "  RViz2 中操作:"
    echo "    1. 点击 '2D Pose Estimate' → 在地图上标记机器人初始位置+朝向"
    echo "    2. 点击 '2D Goal Pose' → 在地图上标记目标位置+朝向"
    echo "    3. 机器人将自动规划路径并导航"
fi
echo "  键盘: i前进 ,后退 j左转 l右转 k停止"
echo ""
echo "  保存运行时地图:"
echo "    ros2 run nav2_map_server map_saver_cli -f ~/go2_map_updated"
