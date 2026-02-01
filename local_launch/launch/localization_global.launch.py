from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():

    cfg = get_package_share_directory('local_launch')

    ekf_global = os.path.join(cfg, 'config', 'ekf_global.yaml')
    navsat = os.path.join(cfg, 'config', 'navsat.yaml')

    navsat_node = Node(
        package='robot_localization',
        executable='navsat_transform_node',
        name='navsat_transform',
        parameters=[navsat],
        remappings=[
            ('imu/data', '/zed/zed_node/imu/data'),
            ('gps/fix', '/gps/fix'),
            ('odometry/filtered', '/odometry/filtered')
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
        navsat_node,
        ekf_global_node
    ])
