from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():

    pkg = get_package_share_directory('local_launch')

    def include(name):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg, 'launch', name)
            )
        )

    return LaunchDescription([
        include('gps.launch.py'),
        include('zed.launch.py'),
        include('localization.launch.py'),
    ])
