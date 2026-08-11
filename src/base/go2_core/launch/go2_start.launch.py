from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, Command, PythonExpression
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
from launch.conditions import IfCondition
import os

def generate_launch_description():

    #获取各功能包
    go2_driver_pkg = get_package_share_directory("go2_driver")
    go2_core_pkg = get_package_share_directory("go2_core")
    go2_slam_pkg = get_package_share_directory("go2_slam")
    go2_perception_pkg = get_package_share_directory("go2_perception")
    
    # 添加启动开关
    use_slamtoolbox = DeclareLaunchArgument(
        name="use_slamtoolbox",
        default_value="true"
    )
    # Point-LIO 3D SLAM (替代 slam_toolbox; use_plio=true 时自动关 slamtoolbox)
    use_plio = DeclareLaunchArgument(
        name="use_plio",
        default_value="false"
    )
    use_plio_cond = IfCondition(
        PythonExpression(["'true' if '", LaunchConfiguration('use_plio'),
                          "' == 'true' else 'false'"]))

    # 里程计融合imu
    go2_robot_localization = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(go2_core_pkg, "launch", "go2_robot_localization.launch.py")
            )
        )

    # 启动驱动包
    go2_driver_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(go2_driver_pkg, "launch", "driver.launch.py")
        )   
    )

    # 点云处理
    go2_pointcloud_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(go2_perception_pkg, "launch", "go2_pointcloud.launch.py")
            )
        )

    # slam-toolbox 配置 (use_plio=true 时自动关闭, 由 Point-LIO 替代)
    go2_slamtoolbox_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(go2_slam_pkg, "launch", "go2_slamtoolbox.launch.py")
            ),
            condition=IfCondition(
                PythonExpression(["'true' if '",
                    LaunchConfiguration('use_slamtoolbox'),
                    "' == 'true' and '", LaunchConfiguration('use_plio'),
                    "' != 'true' else 'false'"]))
        )

    # Point-LIO 3D SLAM (替代 slam_toolbox)
    go2_plio_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(go2_perception_pkg, "launch", "point_lio_nav.launch.py")
            ),
            condition=use_plio_cond
        )

    # 包含rviz2
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(go2_core_pkg, "rviz2", "display.rviz")],
        output='screen'
    )

    return LaunchDescription([
        go2_driver_launch,
        use_slamtoolbox,
        use_plio,
        go2_robot_localization,
        go2_pointcloud_launch,
        go2_plio_launch,
        go2_slamtoolbox_launch,
        rviz_node
    ])