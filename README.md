# GO2 Mapping - 宇树 Go2 SLAM 建图

基于 ROS2 Humble + slam-toolbox 的 Unitree Go2 机器狗建图方案。

## 硬件

- Unitree Go2 EDU
- 网线（PC ↔ 机器狗直连）
- NVIDIA DGX Spark (ARM64)

## 环境

- **Docker**: `unitree_ros2:humble`（ROS2 Humble + CycloneDDS）
- **SLAM**: slam-toolbox + robot-localization
- **容器名**: `go2_slam`

## 快速启动

```bash
bash go2-slam.sh
```

自动完成：配网卡 → 检查连通 → 清理旧进程 → 启动 SLAM + RViz2 + 键盘控制。

## 手动启动

### 1. 配网卡
```bash
sudo ip addr add 192.168.123.100/24 dev enP7s7
ping 192.168.123.161
```

### 2. 进容器
```bash
docker exec -it go2_slam bash
```

### 3. 启动 SLAM（容器内）
```bash
export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"enP7s7\"/></Interfaces></General></Domain></CycloneDDS>"
. /opt/ros/humble/setup.bash
. /home/ros/go2_ws/install/setup.bash
ros2 launch go2_core go2_start.launch.py
```

### 4. 键盘控制（容器内）
```bash
. /opt/ros/humble/setup.bash && . /home/ros/go2_ws/install/setup.bash && ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.3 -p turn:=0.5
```

## RViz2 设置

- Fixed Frame: `base_footprint`（建图前）→ `map`（建图后）
- 添加显示: `/map` `/scan` `/odom`

## 创建容器（首次）

```bash
docker run -d --name go2_slam \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v /home/hjkc/unitree/unitree_ros2:/workspace \
  -v /home/hjkc/pandamic/Maping_DEMO:/home/ros/go2_ws \
  -e DISPLAY=:1 --network host \
  unitree_ros2:humble tail -f /dev/null
```

## 编译（容器内）

```bash
apt install -y ros-humble-robot-localization ros-humble-slam-toolbox ros-humble-diagnostic-updater
. /opt/ros/humble/setup.bash
cd /home/ros/go2_ws && colcon build --symlink-install
```

## 键盘控制

| 键 | 动作 |
|---|---|
| `i` | 前进 |
| `,` | 后退 |
| `j` | 左转 |
| `l` | 右转 |
| `k` | 停止 |
| `q` | 退出 |
| `q/z` | 加减最大速度 |
| `w/x` | 加减线速度 |

## 目录结构

```
GO2_Mapping/
├── src/                    # ROS2 源码
│   ├── base/
│   │   ├── go2_core/       # 启动文件 + 配置
│   │   ├── go2_driver/     # 驱动节点（里程计/TF/关节）
│   │   ├── go2_perception/ # 点云处理
│   │   ├── go2_twist_bridge/ # /cmd_vel → Unitree API
│   │   └── go2_slam/       # SLAM 配置
│   ├── go2_description/    # 机器人 URDF 模型
│   ├── go2_navigation2/    # 导航（待开发）
│   ├── unitree_go/         # Go2 消息定义
│   └── unitree_api/        # Unitree API 消息定义
├── go2-slam.sh             # 一键启动脚本
├── scripts/                # 大模型管理脚本
└── README.md
```

## 故障排查

**抖动**: 容器内进程残留 → `docker restart go2_slam` 后重新启动

**无地图**: 机器人需推动行走一圈，SLAM 才能生成地图

**无数据**: 检查 DDS 配置 → `CYCLONEDDS_URI` 必须绑定 `enP7s7`

**键盘无响应**: 确认狗已进入运动模式（遥控器 L2+B）

## 鸣谢

原始项目: [FishPlusDragon/unitree-go2-slam-toolbox](https://github.com/FishPlusDragon/unitree-go2-slam-toolbox)
