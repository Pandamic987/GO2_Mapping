# Go2 巡逻系统项目

## 项目概述
Unitree Go2 X 四足机器人全自主巡逻系统。ROS2 Jazzy，L2 LiDAR，slam_toolbox + Nav2。

## 关键文件
- 项目方案+日志: ~/Desktop/system.md
- 工作空间: ~/pandamic/Maping_DEMO/
- 启动脚本: ~/Desktop/go2-slam.sh, go2-nav.sh, go2-patrol.sh
- 诊断脚本: ~/Desktop/go2-diag.sh
- 分支: feature/l2-mapping-amcl-fix

## 硬件
- Go2 X (非EDU), L2 LiDAR, 无扩展坞
- 拓展坞已订购(待到货)
- 主机: NVIDIA DGX Spark (ARM64, Ubuntu 24.04)
- 以太网: enP7s7 → Go2 (192.168.123.161), 主机 (192.168.123.100)

## 架构

```
Go2 (机器人)                       DGX Spark (主机)
├─ /utlidar/cloud_deskewed ────→ cloud_accumulation → /scan → AMCL
├─ /utlidar/robot_pose ────────→ driver → /odom → EKF → /odometry/filtered
├─ /utlidar/imu ───────────────→ EKF ↑                    → AMCL motion model
├─ /lf/lowstate ───────────────→ battery_monitor → /battery_status
├─ /lf/sportmodestate ─────────→ driver (body_height)
├─ /api/sport/request ←──────── twist_bridge ← Nav2 ← cmd_vel
└─ 相机(需扩展坞) ──(SDK)──→ camera_capture → qwen_detector → /detection/alert
```

### TF 树
```
map → odom → base_footprint → base_link → imu
 ↑AMCL    ↑EKF(100Hz)       ↑footprint_to_link
 ```

### 导航栈
```
感知: driver + battery_monitor + cloud_accumulation + pointcloud_to_laserscan
定位: map_server + AMCL (粒子滤波) | EKF (robot_localization)
规划: planner_server (NavfnPlanner) + controller_server (DWB) + bt_navigator
```

### 巡逻栈
```
patrol_orchestrator (状态机) + patrol_logger + health_monitor + web_dashboard
```

### 视觉栈
```
camera_capture (多后端) → /camera/image_raw → qwen_detector (Qwen API) → /detection/alert
```

## 常用命令

### 环境
```bash
source /opt/ros/jazzy/setup.bash
source ~/pandamic/Maping_DEMO/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$HOME/.go2_logs/cyclonedds_slam.xml"
```

### 建图
```bash
bash ~/Desktop/go2-slam.sh
# 遥控推狗走一圈，Ctrl+C 关闭
ros2 run nav2_map_server map_saver_cli -f ~/go2_map_l2
```

### 导航
```bash
bash ~/Desktop/go2-nav.sh ~/go2_map_l2.yaml
# RViz: 2D Pose Estimate → 2D Goal Pose
```

### 巡逻
```bash
bash ~/Desktop/go2-patrol.sh [--no-check] [--with-vision]
# 仪表盘: http://127.0.0.1:8080
# 编辑器: http://127.0.0.1:8080/editor
# 视觉:   http://127.0.0.1:8080/vision
```

### 诊断
```bash
bash ~/Desktop/go2-diag.sh
ros2 lifecycle list
ros2 topic hz /scan /odom /imu
```

### 离线仪表盘 (不连Go2)
```bash
python3 /tmp/standalone_dashboard.py &
```

### 视觉离线测试
```bash
ros2 launch go2_patrol trash_detection.launch.py provider:=image_file
# 测试图片目录: ~/go2_test_images/
```

## 已知问题

1. **L2 LiDAR 转 2D scan 质量差** — 社区确认 L2 不适合 AMCL 2D 定位。备选方案:
   - Plan A: slam_toolbox localization 模式 (Karto 扫描匹配)
   - Plan B: 修复 CycloneDDS 类型哈希，直连 Go2 内置 LIO-SAM
   - Plan C: 移植 point_lio_ros2 到 Jazzy

2. **相机需要扩展坞** — 当前用 UDP 组播(不可靠)或离线图片模式(测试用)
   - 扩展坞到手后切换到 SDK VideoClient (API 1001)

3. **DDS param 通信偶发超时** — `ros2 param get/set` 有时挂起，不影响 topic 数据流

## 构建与测试
```bash
colcon build --symlink-install
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest src/go2_patrol/test/ -v
```

## 对话恢复
新对话开头说: "参考 ~/Desktop/system.md，继续开发"
