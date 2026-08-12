#!/bin/bash
# Go2 全自主巡逻系统一键启动
# 用法: bash ~/Desktop/go2-patrol.sh [地图文件] [路网文件] [--no-check] [--with-vision] [--3d]
set -e

echo "=== 🛡️  Go2 自主巡逻系统 ==="

# ── 参数解析 ──
MAP_FILE=""
ROUTE_FILE=""
SKIP_CONNECT=false
WITH_VISION=false
THREED_MODE=false

for arg in "$@"; do
    case "$arg" in
        --no-check) SKIP_CONNECT=true ;;
        --with-vision) WITH_VISION=true ;;
        --3d) THREED_MODE=true ;;
        *.yaml|*.yml)
            if [ -z "$MAP_FILE" ]; then
                MAP_FILE="$arg"
            else
                ROUTE_FILE="$arg"
            fi
            ;;
    esac
done

MAP_FILE="${MAP_FILE:-$HOME/go2_map_l2.yaml}"
ROUTE_FILE="${ROUTE_FILE:-$HOME/go2_patrol_route.yaml}"
LOG_DIR="$HOME/.go2_logs"
mkdir -p "$LOG_DIR"

# ── 地图检查 ──
if [ ! -f "$MAP_FILE" ]; then
    echo "❌ 地图文件不存在: $MAP_FILE"
    echo ""
    echo "   先建图并保存:"
    echo "   1. bash ~/Desktop/go2-slam.sh"
    echo "   2. 键盘遥控推狗走一圈"
    echo "   3. Ctrl+C 关闭"
    echo "   4. ros2 run nav2_map_server map_saver_cli -f ~/go2_map_l2"
    exit 1
fi

# ── 路网检查 (自动从模板拷贝) ──
ROUTE_TEMPLATE="$HOME/pandamic/Maping_DEMO/src/go2_patrol/config/patrol_route.yaml"
if [ ! -f "$ROUTE_FILE" ]; then
    echo "📋 路网文件不存在，从模板拷贝..."
    cp "$ROUTE_TEMPLATE" "$ROUTE_FILE"
    echo "⚠️  请编辑路网点坐标后再运行: $ROUTE_FILE"
    echo "   在 RViz 中用 '2D Pose Estimate' 确认各点坐标后填入"
fi

echo "📍 地图: $MAP_FILE"
echo "🗺️  路网: $ROUTE_FILE"
echo "🧭 定位: $([ "$THREED_MODE" = true ] && echo '3D (Point-LIO, 跳过 AMCL)' || echo '2D (AMCL, 加 --3d 切换)')"
echo "📷 视觉检测: $([ "$WITH_VISION" = true ] && echo '已启用' || echo '未启用 (加 --with-vision 开启)')"
echo "📝 日志: $LOG_DIR/"

# ── 清理 ──
pkill -f slam_toolbox 2>/dev/null || true
pkill -f pointlio_mapping 2>/dev/null || true
pkill -f cloud_map_to_2d 2>/dev/null || true
pkill -f patrol_orchestrator 2>/dev/null || true
pkill -f qwen_detector 2>/dev/null || true
pkill -f camera_capture 2>/dev/null || true

# ── 配网卡 ──
sudo ip addr add 192.168.123.100/24 dev enP7s7 2>/dev/null || true

# ── 连通性检查 ──
if ! $SKIP_CONNECT; then
    if ping -c1 -W1 192.168.123.161 >/dev/null 2>&1; then
        echo "✅ Go2 已连通 (192.168.123.161)"
    else
        echo "❌ Go2 (192.168.123.161) 未连通！"
        echo "   请开机+插网线到 enP7s7，或加 --no-check 跳过检查"
        exit 1
    fi
else
    echo "⚠️  跳过连通检查"
fi

# ── CycloneDDS ──
CYCLONE_XML="$LOG_DIR/cyclonedds_patrol.xml"
cat > "$CYCLONE_XML" << 'EOF'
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
EOF
export CYCLONEDDS_URI="file://$CYCLONE_XML"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export DISPLAY="${DISPLAY:-:1}"

# ── ROS 环境 ──
source /opt/ros/jazzy/setup.bash
source ~/pandamic/Maping_DEMO/install/setup.bash

# ── 启动导航栈 (driver + ekf + pointcloud + 定位 + Nav2 + RViz + battery_monitor) ──
echo ""
if $THREED_MODE; then
    echo "🚀 启动导航栈 (3D 定位: Point-LIO)..."
else
    echo "🚀 启动导航栈 (2D 定位: AMCL)..."
fi
if $THREED_MODE; then
    ros2 launch go2_navigation2 go2_nav2.launch.py map:="$MAP_FILE" localization:=plio \
        > "$LOG_DIR/patrol_nav.log" 2>&1 &
else
    ros2 launch go2_navigation2 go2_nav2.launch.py map:="$MAP_FILE" \
        > "$LOG_DIR/patrol_nav.log" 2>&1 &
fi
NAV_PID=$!
echo "   PID: $NAV_PID"

echo "⏳ 等待导航栈就绪 (15s)..."
sleep 15

# 检查关键节点
echo "📊 关键节点状态:"
ros2 node list 2>/dev/null | grep -E "amcl|pointlio|cloud_map|battery|map_server|planner|controller|bt_navigator" || echo "  (节点尚在启动中...)"

# ── 启动巡逻引擎 ──
echo ""
echo "🛡️  启动巡逻引擎..."
ros2 launch go2_patrol patrol.launch.py \
    route_file:="$ROUTE_FILE" \
    low_battery_pct:=0.25 \
    charged_pct:=0.85 \
    waypoint_timeout:=120.0 \
    > "$LOG_DIR/patrol_engine.log" 2>&1 &
PATROL_PID=$!
echo "   PID: $PATROL_PID"
sleep 3

# ── 可选: 视觉检测 ──
VISION_PID=""
if $WITH_VISION; then
    echo ""
    echo "📷 启动视觉检测 (Qwen API)..."
    ros2 launch go2_patrol trash_detection.launch.py \
        > "$LOG_DIR/patrol_vision.log" 2>&1 &
    VISION_PID=$!
    echo "   PID: $VISION_PID"
fi

# ── Web 仪表盘 ──
DASHBOARD_PORT=8080
echo ""
echo "🌐 启动 Web 仪表盘..."
ros2 run go2_patrol web_dashboard --ros-args \
    -p port:=$DASHBOARD_PORT \
    -p host:=0.0.0.0 \
    > "$LOG_DIR/patrol_dashboard.log" 2>&1 &
DASHBOARD_PID=$!
echo "   PID: $DASHBOARD_PID (http://$(hostname -I 2>/dev/null | awk '{print $1}'):$DASHBOARD_PORT)"

# ── 状态汇总 ──
sleep 2
echo ""
echo "╔══════════════════════════════════════════╗"
echo "║  🛡️  Go2 巡逻系统已启动                   ║"
echo "╠══════════════════════════════════════════╣"
echo "║  定位: $([ "$THREED_MODE" = true ] && echo '3D (Point-LIO)' || echo '2D (AMCL)')"
echo "║  进程:                                    ║"
echo "║    导航栈     PID: $NAV_PID"
echo "║    巡逻引擎   PID: $PATROL_PID"
echo "║    Web仪表盘  PID: $DASHBOARD_PID"
[ -n "$VISION_PID" ] && echo "║    视觉检测   PID: $VISION_PID"
echo "╠══════════════════════════════════════════╣"
echo "║  Web仪表盘: http://$(hostname -I 2>/dev/null | awk '{print $1}'):$DASHBOARD_PORT"
echo "╠══════════════════════════════════════════╣"
echo "║  监控话题:                                ║"
echo "║    ros2 topic echo /patrol/state          ║"
echo "║    ros2 topic echo /patrol/stats          ║"
echo "║    ros2 topic echo /patrol/health         ║"
echo "║    ros2 topic echo /battery_status        ║"
echo "║    ros2 topic echo /battery/warning       ║"
echo "╠══════════════════════════════════════════╣"
echo "║  控制:                                    ║"
echo "║    暂停: ros2 service call /patrol/pause  ║"
echo "║          std_srvs/srv/SetBool \"{data: true}\""
echo "║    恢复: ros2 service call /patrol/pause  ║"
echo "║          std_srvs/srv/SetBool \"{data: false}\""
echo "║    跳过: ros2 service call /patrol/skip   ║"
echo "║          std_srvs/srv/SetBool \"{data: true}\""
echo "╠══════════════════════════════════════════╣"
echo "║  停止: kill $NAV_PID $PATROL_PID $DASHBOARD_PID $VISION_PID"
echo "║  日志: ls $LOG_DIR/"
echo "╚══════════════════════════════════════════╝"
