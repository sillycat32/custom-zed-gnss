from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():

    cfg = get_package_share_directory('local_launch')
    navsat = os.path.join(cfg, 'config', 'navsat.yaml')

    navsat_node = Node(
        package='robot_localization',
        executable='navsat_transform_node',
        name='navsat_transform_datum',
        parameters=[navsat],
        remappings=[
            ('imu/data', '/zed/zed_node/imu/data'),
            ('gps/fix', '/gps/fix'),
            ('odometry/filtered', '/odometry/filtered')
        ],
        output='screen'
    )

    return LaunchDescription([navsat_node])
