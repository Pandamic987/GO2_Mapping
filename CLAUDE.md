# Go2 巡逻系统项目

## 项目概述
Unitree Go2 X 四足机器人全自主巡逻系统。ROS2 Jazzy，L2 LiDAR，slam_toolbox + Nav2 + Point-LIO（3D SLAM 备选）。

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
├─ /utlidar/cloud_deskewed ──┬──→ cloud_accumulation → /scan → AMCL (2D 旧方案)
│                            └──→ Point-LIO → /aft_mapped_to_init → map→base_footprint
│                                  └→ /cloud_registered → cloud_map_to_2d → /map (3D 新方案)
├─ /utlidar/robot_pose ──────┬──→ driver → /odom → EKF → /odometry/filtered
├─ /utlidar/imu ─────────────┴──→ EKF ↑                    → AMCL motion model
├─ /lf/lowstate ───────────────→ battery_monitor → /battery_status
├─ /lf/sportmodestate ─────────→ driver (body_height)
├─ /api/sport/request ←──────── twist_bridge ← Nav2 ← cmd_vel
└─ 相机(需扩展坞) ──(SDK)──→ camera_capture → qwen_detector → /detection/alert
```

Point-LIO 完整模式 TF: `map → odom → base_footprint → base_link → imu`
- `map → base_footprint`: Point-LIO 全局定位 (替代 AMCL)
- `odom → base_footprint`: EKF 高频平滑
- `map → odom`: cloud_map_to_2d 计算 (Point-LIO ∘ EKF⁻¹)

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
bash ~/Desktop/go2-slam.sh              # 2D 建图 (slam_toolbox)
bash ~/Desktop/go2-slam.sh --plio       # 3D 建图 (Point-LIO, 替代 slam_toolbox)
# 遥控推狗走一圈，Ctrl+C 关闭
ros2 run nav2_map_server map_saver_cli -f ~/go2_map_l2
```

### 导航
```bash
bash ~/Desktop/go2-nav.sh ~/go2_map_l2.yaml       # 2D 定位 (AMCL)
bash ~/Desktop/go2-nav.sh ~/go2_map_l2.yaml --3d  # 3D 定位 (Point-LIO, 跳过 AMCL)
bash ~/Desktop/go2-nav.sh ~/go2_map_l2.yaml --slam  # slam_toolbox 定位 (Karto)
# RViz: 2D Pose Estimate → 2D Goal Pose
```
> `--slam` 需要 posegraph 地图（2D 建图时调用 `/slam_toolbox/serialize_map` 服务保存，见 go2-slam.sh 底部提示）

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

### 仪表盘 (不连 Go2 也可运行)
```bash
ros2 run go2_patrol web_dashboard --ros-args -p port:=8080
# 访问: http://127.0.0.1:8080  |  /editor 路网编辑器  |  /vision 识图截图
```

### 视觉离线测试
```bash
ros2 launch go2_patrol trash_detection.launch.py provider:=image_file
# 测试图片目录: ~/go2_test_images/
```

### Point-LIO 3D SLAM (Plan C 已实现)
```bash
# 完整 3D SLAM: L2 → 3D 地图 → /map 栅格 → Nav2
ros2 launch go2_perception point_lio_nav.launch.py
# 纯里程计模式 (替代 EKF 的 /odom 输入, 保留 slam_toolbox 2D 定位)
ros2 launch go2_perception point_lio_nav.launch.py odom_only:=true
# 单独启动 Point-LIO (带 RViz)
ros2 launch point_lio mapping_go2_l2.launch.py rviz:=true
```
> 需要先 `bash ~/Desktop/go2-slam.sh` 提供 L2 点云 + IMU (主机侧直接订阅 /utlidar/cloud_deskewed)

## 已知问题

1. **L2 LiDAR 转 2D scan 质量差** — 社区确认 L2 不适合 AMCL 2D 定位。备选方案:
   - Plan A: slam_toolbox localization 模式 (Karto 扫描匹配)
   - Plan B: 修复 CycloneDDS 类型哈希，直连 Go2 内置 LIO-SAM
   - Plan C: **Point-LIO 3D SLAM (已移植 Jazzy)** ✅ — 绕过 2D 投影，直接消费 L2 原始点云
     - `src/point_lio_ros2/` (go2_l2.yaml + mapping_go2_l2.launch.py)
     - `cloud_map_to_2d` 节点: /cloud_registered → /map (z切片投影) + map→odom TF
     - ⚠️ L2 点云 frame_id 是 L2 传感器系, 近似 base_footprint; 严格场景需标定外参

2. **相机需要扩展坞** — 当前用 UDP 组播(不可靠)或离线图片模式(测试用)
   - 扩展坞到手后切换到 SDK VideoClient (API 1001)

3. **DDS param 通信偶发超时** — `ros2 param get/set` 有时挂起，不影响 topic 数据流

## 构建与测试
```bash
colcon build --symlink-install
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest src/go2_patrol/test/ -v
```

