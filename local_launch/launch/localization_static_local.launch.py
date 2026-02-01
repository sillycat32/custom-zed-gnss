from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():

    cfg = get_package_share_directory('local_launch')
    ekf_local = os.path.join(cfg, 'config', 'ekf_local.yaml')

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

    return LaunchDescription([
        static_tf,
        ekf_local_node
    ])
