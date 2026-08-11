"""Point-LIO 完整导航栈: L2 → 3D SLAM → 2D 栅格地图 → Nav2

启动:
  ros2 launch go2_perception point_lio_nav.launch.py
  ros2 launch go2_perception point_lio_nav.launch.py odom_only:=true   # 纯里程计

TF 树:
  map → odom → base_footprint → base_link → imu
  map → base_footprint 由 Point-LIO 发布 (全局定位, 替代 AMCL)
  odom → base_footprint 由 EKF 发布 (高频平滑)
  map → odom 由 cloud_map_to_2d 计算
"""
from launch import LaunchDescription, conditions
from launch.actions import DeclareLaunchArgument
from launch.substitutions import (
    LaunchConfiguration, PathJoinSubstitution, PythonExpression)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    odom_only_arg = DeclareLaunchArgument(
        "odom_only", default_value="false",
        description="true: 纯里程计 (发布 /odom_corrected) | false: 完整3D SLAM")

    # ── Point-LIO (L2 3D SLAM) ──
    pointlio_node = Node(
        package="point_lio",
        executable="pointlio_mapping",
        name="pointlio_mapping",
        output="screen",
        parameters=[
            PathJoinSubstitution([
                FindPackageShare("point_lio"),
                "config", "go2_l2.yaml"
            ]),
            {
                # odom_only: 纯里程计 (true) / 完整SLAM (false)
                "odom_only": PythonExpression([
                    "'true' if '", LaunchConfiguration("odom_only"),
                    "' == 'true' else 'false'"]),
                "filter_size_surf": 0.4,
                "filter_size_map": 0.4,
                "cube_side_length": 1000.0,
                "prop_at_freq_of_imu": True,
                "check_satu": True,
                "init_map_size": 10,
                "point_filter_num": 3,
                "space_down_sample": True,
                "runtime_pos_log_enable": False,
                # 完整SLAM: map→base_footprint; 纯里程计: odom→base_footprint
                "odom_header_frame_id": PythonExpression([
                    "'odom' if '", LaunchConfiguration("odom_only"),
                    "' == 'true' else 'map'"]),
                "odom_child_frame_id": "base_footprint",
            }
        ],
    )

    # ── 3D→2D 桥接 (完整SLAM模式) ──
    bridge_node = Node(
        package="go2_perception",
        executable="cloud_map_to_2d",
        name="cloud_map_to_2d",
        output="screen",
        parameters=[{
            "world_frame": "map",
            "base_frame": "base_footprint",
            "cloud_topic": "/cloud_registered",
            "odom_plio": "/aft_mapped_to_init",
            "odom_ekf": "/odometry/filtered",
            "resolution": 0.05,
            "min_z": 0.0,
            "max_z": 0.4,
        }],
        condition=conditions.IfCondition(PythonExpression([
            "'false' if '", LaunchConfiguration("odom_only"),
            "' == 'true' else 'true'"])),
    )

    return LaunchDescription([
        odom_only_arg,
        pointlio_node,
        bridge_node,
    ])
