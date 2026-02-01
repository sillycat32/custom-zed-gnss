from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import TimerAction
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():

    cfg = get_package_share_directory('local_launch')

    ekf_local = os.path.join(cfg, 'config', 'ekf_local.yaml')
    ekf_global = os.path.join(cfg, 'config', 'ekf_global.yaml')
    navsat = os.path.join(cfg, 'config', 'navsat.yaml')

    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0', '0', '0', '0', '0', '0',
                   'zed_camera_link', 'gps'],
        output='screen'
    )

    ekf_local_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_local',
        parameters=[ekf_local],
        output='screen'
    )

    navsat_node = Node(
        package='robot_localization',
        executable='navsat_transform_node',
        name='navsat_transform',
        parameters=[navsat],
        remappings=[
            ('imu/data', '/zed/zed_node/imu/data'),
            ('gps/fix', '/gps/fix'),
            ('odometry/filtered', '/odometry/local')
        ],
        output='screen'
    )

    ekf_global_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_global',
        parameters=[ekf_global],
        output='screen'
    )

    return LaunchDescription([
        ekf_local_node,

        TimerAction(period=2.0, actions=[static_tf]),
        TimerAction(period=6.0, actions=[navsat_node]),
        TimerAction(period=12.0, actions=[ekf_global_node]),
    ])
