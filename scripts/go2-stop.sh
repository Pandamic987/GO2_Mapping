#!/bin/bash
# Go2 全栈停止 — 供 systemd ExecStop / 手动清理使用
# 用法: bash ~/pandamic/Maping_DEMO/scripts/go2-stop.sh

echo "🧹 停止 Go2 全栈..."

# 1. 先停启动器 (防止子进程被重启)
pkill -f "ros2 launch" 2>/dev/null
pkill -f "ros2 run" 2>/dev/null
sleep 1

# 2. 巡逻栈
pkill -f "patrol_orchestrator" 2>/dev/null
pkill -f "patrol_logger" 2>/dev/null
pkill -f "health_monitor" 2>/dev/null
pkill -f "web_dashboard" 2>/dev/null
pkill -f "battery_monitor" 2>/dev/null

# 3. 视觉栈
pkill -f "qwen_detector" 2>/dev/null
pkill -f "camera_capture" 2>/dev/null

# 4. 定位栈
pkill -f "amcl" 2>/dev/null
pkill -f "slam_toolbox" 2>/dev/null
pkill -f "pointlio_mapping" 2>/dev/null
pkill -f "cloud_map_to_2d" 2>/dev/null
pkill -f "map_server" 2>/dev/null
pkill -f "ekf_node" 2>/dev/null

# 5. 导航栈
pkill -f "planner_server" 2>/dev/null
pkill -f "controller_server" 2>/dev/null
pkill -f "bt_navigator" 2>/dev/null
pkill -f "behavior_server" 2>/dev/null
pkill -f "smoother_server" 2>/dev/null
pkill -f "velocity_smoother" 2>/dev/null
pkill -f "lifecycle_manager" 2>/dev/null

# 6. 驱动 & 感知
pkill -f "go2_driver" 2>/dev/null
pkill -f "twist_bridge" 2>/dev/null
pkill -f "obstacle_range" 2>/dev/null
pkill -f "cloud_accumulation" 2>/dev/null
pkill -f "pointcloud_to_laserscan" 2>/dev/null
pkill -f "lowstate_to_imu" 2>/dev/null
pkill -f "footprint_to_link" 2>/dev/null

# 7. 模型 & 显示
pkill -f "robot_state_publisher" 2>/dev/null
pkill -f "rviz2" 2>/dev/null

# 8. 键盘
pkill -f "teleop_twist_keyboard" 2>/dev/null

sleep 1
LEFT=$(ps aux | grep -E 'go2_|slam_|rviz|ekf_|amcl|nav2|teleop|twist_bridge|pointcloud|patrol|qwen|camera' | grep -v grep | wc -l)
echo "✅ 停止完成 (剩余 $LEFT 个相关进程)"
