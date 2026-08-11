from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    go2_nav2_pkg = get_package_share_directory("go2_navigation2")
    go2_core_pkg = get_package_share_directory("go2_core")
    go2_desc_pkg = get_package_share_directory("go2_description")
    go2_driver_pkg = get_package_share_directory("go2_driver")
    go2_perception_pkg = get_package_share_directory("go2_perception")

    map_arg = DeclareLaunchArgument(
        "map",
        default_value=os.path.expanduser("~/go2_map.yaml"),
    )
    localization_arg = DeclareLaunchArgument(
        "localization", default_value="amcl",
        description="定位方案: amcl (2D粒子滤波, 默认) | plio (Point-LIO 3D SLAM)")
    use_sim_time = LaunchConfiguration("use_sim_time", default="false")
    params_file = os.path.join(go2_nav2_pkg, "config", "nav2_params.yaml")

    # 定位方式选择
    loc = LaunchConfiguration("localization")
    use_amcl = PythonExpression(
        ["'true' if '", loc, "' == 'amcl' else 'false'"])
    use_plio = PythonExpression(
        ["'true' if '", loc, "' == 'plio' else 'false'"])

    # === 感知层 (7 nodes) ===
    driver_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(go2_driver_pkg, "launch", "driver.launch.py")
        ),
        launch_arguments=[("use_rviz", "false")]
    )

    ekf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(go2_core_pkg, "launch", "go2_robot_localization.launch.py")
        )
    )

    pointcloud_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(go2_perception_pkg, "launch", "go2_pointcloud.launch.py")
        )
    )

    robot_model_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(go2_desc_pkg, "launch", "display.launch.py")
        ),
        launch_arguments=[("use_joint_state_publisher", "false")]
    )

    # === 定位层 ===
    # amcl 模式: map_server 加载静态地图 + AMCL 粒子滤波
    map_server = Node(
        package="nav2_map_server", executable="map_server", name="map_server",
        parameters=[{"yaml_filename": LaunchConfiguration("map")}],
        condition=IfCondition(use_amcl),
    )
    amcl = Node(
        package="nav2_amcl", executable="amcl", name="amcl",
        parameters=[params_file],
        condition=IfCondition(use_amcl),
    )
    lifecycle_loc = Node(
        package="nav2_lifecycle_manager", executable="lifecycle_manager",
        name="lifecycle_manager_localization",
        parameters=[{"autostart": True, "node_names": ["map_server", "amcl"]}],
        condition=IfCondition(use_amcl),
    )

    # plio 模式: Point-LIO 3D SLAM (替代 AMCL)
    # 提供: /aft_mapped_to_init + /cloud_registered → /map + map→odom TF
    point_lio_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(go2_perception_pkg, "launch", "point_lio_nav.launch.py")
        ),
        condition=IfCondition(use_plio),
    )

    # === 导航层 (6 nodes: planner + controller + BT + behavior + smoother + costmaps) ===
    planner = Node(
        package="nav2_planner", executable="planner_server", name="planner_server",
        parameters=[params_file],
    )
    controller = Node(
        package="nav2_controller", executable="controller_server", name="controller_server",
        parameters=[params_file],
        remappings=[("cmd_vel", "cmd_vel_nav")],
    )
    bt_navigator = Node(
        package="nav2_bt_navigator", executable="bt_navigator", name="bt_navigator",
        parameters=[params_file],
    )
    behavior = Node(
        package="nav2_behaviors", executable="behavior_server", name="behavior_server",
        parameters=[params_file],
    )
    smoother = Node(
        package="nav2_smoother", executable="smoother_server", name="smoother_server",
        parameters=[params_file],
    )
    velocity_smoother = Node(
        package="nav2_velocity_smoother", executable="velocity_smoother",
        name="velocity_smoother",
        parameters=[params_file],
        remappings=[("cmd_vel", "cmd_vel_nav"), ("cmd_vel_smoothed", "cmd_vel")],
    )

    lifecycle_nav = Node(
        package="nav2_lifecycle_manager", executable="lifecycle_manager",
        name="lifecycle_manager_navigation",
        parameters=[{"autostart": True, "node_names": [
            "planner_server", "controller_server", "smoother_server",
            "bt_navigator", "behavior_server", "velocity_smoother",
            "global_costmap", "local_costmap",
        ]}],
    )

    # === RViz (Go2定制配置) ===
    rviz_config = os.path.join(go2_nav2_pkg, "config", "go2_nav2.rviz")
    rviz = Node(
        package="rviz2", executable="rviz2", name="rviz2",
        arguments=["-d", rviz_config],
        # 若自定义配置加载失败，回退到 nav2 默认配置
        # arguments=["-d", rviz_config],
    )

    return LaunchDescription([
        LogInfo(msg="=== Go2 Navigation2 ==="),
        map_arg, localization_arg,
        driver_launch, ekf_launch, pointcloud_launch, robot_model_launch,
        point_lio_launch,
        map_server, amcl, lifecycle_loc,
        planner, controller, velocity_smoother, bt_navigator, behavior, smoother, lifecycle_nav,
        rviz,
    ])
