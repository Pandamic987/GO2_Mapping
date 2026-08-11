"""Go2 X L2 LiDAR 专用 Point-LIO 启动

两种模式:
  mode:=odom_only  纯里程计模式 (发布 /odom_corrected, 替代 EKF 的 /odom 输入)
  mode:=mapping    完整 3D SLAM (发布 /aft_mapped_to_init + /cloud_registered)

数据来源: Go2 本体直接发布 /utlidar/cloud_deskewed + /utlidar/imu,
不需要 unilidar_sdk2 (与官方 launch 不同)。
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    mode_arg = DeclareLaunchArgument(
        "mode", default_value="mapping",
        description="odom_only: 纯里程计 | mapping: 完整3D SLAM")

    rviz_arg = DeclareLaunchArgument(
        "rviz", default_value="false",
        description="是否启动 RViz (Go2 远程调试默认关闭)")

    # 参数文件 (Go2 L2 专用)
    params = [
        PathJoinSubstitution([
            FindPackageShare("point_lio"),
            "config", "go2_l2.yaml"
        ]),
        {
            "odom_only": LaunchConfiguration("mode") == "odom_only",
            # L2 点云更密, 增大下采样体素 (官方默认 0.1 用于 L1)
            "filter_size_surf": 0.4,
            "filter_size_map": 0.4,
            "cube_side_length": 1000.0,
            # Go2 L2 内置 IMU 频率约 250Hz
            "prop_at_freq_of_imu": True,
            "check_satu": True,
            "init_map_size": 10,
            "point_filter_num": 3,  # L2 点密, 每3点取1
            "space_down_sample": True,
            "runtime_pos_log_enable": False,
            # 输出 TF: odom → base_footprint (与现有 TF 树一致)
            # 注意: Point-LIO body frame 是 L2 传感器系, 近似 base_footprint
            #       严格场景需用 extrinsic 补偿, 见 README
            "odom_header_frame_id": "odom",
            "odom_child_frame_id": "base_footprint",
        }
    ]

    laser_mapping_node = Node(
        package="point_lio",
        executable="pointlio_mapping",
        name="pointlio_mapping",
        output="screen",
        parameters=params,
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz",
        arguments=["-d", PathJoinSubstitution([
            FindPackageShare("point_lio"),
            "rviz_cfg", "loam_livox.rviz"
        ])],
        condition=IfCondition(LaunchConfiguration("rviz")),
        prefix="nice",
    )

    return LaunchDescription([
        mode_arg,
        rviz_arg,
        laser_mapping_node,
        rviz_node,
    ])
