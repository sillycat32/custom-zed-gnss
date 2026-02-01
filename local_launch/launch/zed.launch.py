from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():

    zed_pkg = get_package_share_directory('zed_wrapper')
    zed_params = os.path.join(
        os.environ['HOME'],
        'zed_gps_ws/src/zed-ros2-wrapper/zed_wrapper/config/zed2.yaml'
    )

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(zed_pkg, 'launch', 'zed_camera.launch.py')
            ),
            launch_arguments={
                'camera_model': 'zed2',
                'ros_params_override_path': zed_params,
                'positional_tracking': 'true',
                'publish_tf': 'false'
            }.items()
        )
    ])
    

