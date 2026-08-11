# Go2 全自主巡逻系统

Unitree Go2 X 四足机器人 · ROS2 Jazzy · L2 LiDAR · slam_toolbox + Nav2。

## 快速开始

```bash
source /opt/ros/jazzy/setup.bash
source ~/pandamic/Maping_DEMO/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$HOME/.go2_logs/cyclonedds_slam.xml"

# 建图: 遥控推狗走一圈
bash ~/Desktop/go2-slam.sh

# 导航: 加载地图，RViz 中 2D Pose → 2D Goal
bash ~/Desktop/go2-nav.sh ~/go2_map_l2.yaml

# 巡逻: 按路网自动导航
bash ~/Desktop/go2-patrol.sh
```

## 仪表盘

```
http://localhost:8080          — 巡逻状态 + 地图轨迹
http://localhost:8080/editor   — 路网编辑器（点击添加、拖拽调整）
http://localhost:8080/vision   — 垃圾检测截图
```

离线模式（不连 Go2）：
```bash
python3 /tmp/standalone_dashboard.py &
```

## 视觉模块

### 默认：离线图片测试

不需要 Go2。把图片放到 `~/go2_test_images/` 即可循环检测：

```bash
ros2 launch go2_patrol trash_detection.launch.py
```

### 扩展坞到货后切换推流

**方式一：UDP 组播（可能无需扩展坞）**
```bash
ros2 launch go2_patrol trash_detection.launch.py provider:=udp
```
> Go2 开机可能自动向 `230.1.1.1:1720` 推流。若日志显示"UDP 视频流无数据"则改用方式二。

**方式二：Unitree SDK（需要扩展坞 + 安装 SDK）**
```bash
pip install unitree_sdk2py
ros2 launch go2_patrol trash_detection.launch.py provider:=sdk
```
> 通过 DDS RPC 调用 API 1001 `GetImageSample`，延迟 ~92ms，可靠。

### 注意事项

1. **DASHSCOPE_API_KEY**：需要阿里云百炼 API Key。
   ```bash
   export DASHSCOPE_API_KEY='sk-你的key'
   ```

2. **Go2 相机独占**：启动检测前关闭手机 App。

3. **UDP 不可靠**：取决于 Go2 固件是否开机推流。不可用时切到 `image_file` 或 `sdk`。

4. **sdk 模式需扩展坞**：`unitree_sdk2py` 依赖 Go2 内部 DDS 服务。

5. **Qwen API 费用**：约 ¥0.0008/张。巡逻模式每 10s 一次，约 ¥0.29/小时。

### 相机后端一览

| 后端 | Go2 | 扩展坞 | 来源 | 延迟 |
|------|:--:|:-----:|------|:---:|
| `image_file` | ❌ | ❌ | `~/go2_test_images/` | — |
| `webcam` | ❌ | ❌ | USB 摄像头 | <50ms |
| `udp` | ✅ | ❌ | UDP 组播 | ~200ms |
| `sdk` | ✅ | ✅ | API 1001 | ~92ms |

## 巡逻控制

```bash
ros2 service call /patrol/pause std_srvs/srv/SetBool "{data: true}"   # 暂停
ros2 service call /patrol/pause std_srvs/srv/SetBool "{data: false}"  # 恢复
ros2 service call /patrol/skip std_srvs/srv/SetBool "{data: true}"    # 跳过
ros2 service call /patrol/reload_route std_srvs/srv/Trigger           # 热重载路网
```

## 路网

编辑 `~/go2_patrol_route.yaml`，或在浏览器 `/editor` 可视化编辑：
```yaml
waypoints:
  - name: "充电桩"
    pose: [1.5, 0.8, 0.0]
    type: "dock"
  - name: "垃圾桶"
    pose: [3.2, 1.5, 1.57]
    type: "inspect"
    wait_sec: 5
```

## 构建与测试

```bash
colcon build --symlink-install
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest src/go2_patrol/test/ -v
```

## 依赖

```bash
/usr/bin/python3 -m pip install --break-system-packages -r src/go2_patrol/requirements.txt
```

## Point-LIO 3D SLAM（Plan C）

L2 是 3D 非重复扫描雷达，转 2D scan 后 AMCL 定位质量差。**Point-LIO 直接消费 L2 原始点云做 3D SLAM**，绕过 2D 投影瓶颈。

### 依赖安装（一次性）

```bash
sudo apt install -y ros-jazzy-pcl-ros ros-jazzy-visualization-msgs
```

### 启动

```bash
# 完整 3D SLAM: L2 → 3D地图 → /map 栅格 → Nav2
ros2 launch go2_perception point_lio_nav.launch.py

# 纯里程计模式: 只输出 /odom_corrected, 供 EKF/AMCL 使用
ros2 launch go2_perception point_lio_nav.launch.py odom_only:=true
```

> 前提：`bash ~/Desktop/go2-slam.sh` 已运行（提供 `/utlidar/cloud_deskewed` + `/utlidar/imu`）。

### 架构

```
L2 → /utlidar/cloud_deskewed ─→ Point-LIO (3D SLAM)
       ├→ /aft_mapped_to_init   (6DOF 全局定位, map→base_footprint)
       └→ /cloud_registered     (实时3D地图)
                  ↓ cloud_map_to_2d (z切片 0-0.4m)
               /map (栅格地图) + map→odom TF → Nav2
```

### 验证

```bash
ros2 topic hz /Odometry        # Point-LIO 里程计
ros2 topic echo /cloud_registered  # 3D 地图
ros2 topic hz /map             # 2D 栅格地图
```

### 已知限制

- L2 与 base_footprint 外参未标定，`odom_child_frame_id` 暂设为 `base_footprint`（近似）
- `go2_l2.yaml` 中 `timestamp_unit: 0`（秒），若实机点云 time 字段为纳秒需改 `3`
- 实机联调需确认 `/utlidar/imu` 的频率（`imu_time_inte` 当前 0.004 对应 250Hz）

## 已知问题

- **L2 LiDAR AMCL 定位不稳**：3D→2D 投影质量差。备选：slam_toolbox 定位模式、Point-LIO 3D SLAM（见上）
- **DDS param 偶发超时**：不影响 topic 数据流
- **双网口 IP 冲突**：树莓派和 Go2 不能同网段
