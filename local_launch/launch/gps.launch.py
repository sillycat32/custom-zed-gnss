from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='gps_debug',
            executable='udp_gps_node',
            name='gps_udp_node',
            output='screen',
            parameters=[
                {'port': 5005},
                {'frame_id': 'gps'}
            ]
        )
    ])
