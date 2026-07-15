#!/bin/bash
# ============================================================
# 宇树 Go2 SLAM + 大模型 启动命令大全
# 保存于: ~/Desktop/LLM管理/startup-guide.sh
# ============================================================

# -----------------------------------------------------------
# 1. 连接 Go2 机器狗
# -----------------------------------------------------------

# 配网卡 IP（直连机器狗）
sudo ip addr add 192.168.123.100/24 dev enP7s7

# 验证连通
ping 192.168.123.161

# -----------------------------------------------------------
# 2. 启动 Go2 SLAM 建图（Docker 容器内）
# -----------------------------------------------------------

# 启动 SLAM launch（Rviz2 + 驱动 + 建图）
docker exec -e DISPLAY=:1 -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp go2_slam bash -c 'CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"enP7s7\"/></Interfaces></General></Domain></CycloneDDS>" . /opt/ros/humble/setup.bash && . /home/ros/go2_ws/install/setup.bash && ros2 launch go2_core go2_start.launch.py'

# -----------------------------------------------------------
# 3. 进入 Docker 容器交互
# -----------------------------------------------------------

docker exec -it go2_slam bash
# 进去后加载环境：
# . /opt/ros/humble/setup.bash && . /home/ros/go2_ws/install/setup.bash

# -----------------------------------------------------------
# 4. 键盘控制机器狗
# -----------------------------------------------------------

# 在容器内运行：
# ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.3 -p turn:=0.5
# i=前进 ,=后退 j=左转 l=右转 k=停止 q=退出

# -----------------------------------------------------------
# 5. 查看传感器数据
# -----------------------------------------------------------

# 在容器内：
# ros2 topic list                          # 所有话题
# ros2 topic hz /scan                      # 激光频率
# ros2 topic hz /joint_states              # 关节状态频率
# ros2 topic hz /odom                      # 里程计频率
# ros2 topic echo /lf/sportmodestate       # 运动状态

# -----------------------------------------------------------
# 6. 大模型 (vLLM + Open WebUI)
# -----------------------------------------------------------

# 启动
bash ~/Desktop/LLM管理/llm-start.sh

# 停止
bash ~/Desktop/LLM管理/llm-stop.sh

# 清理僵尸显存
bash ~/Desktop/LLM管理/llm-clean.sh

# -----------------------------------------------------------
# 7. RViz2 可视化提示
# -----------------------------------------------------------

# Global Options → Fixed Frame = base_footprint
# 建图完成后切换为 map
# Add → By topic → /map 显示地图
# Add → By topic → /scan 显示激光
