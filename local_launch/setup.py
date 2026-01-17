from setuptools import setup
import os
from glob import glob

package_name = 'local_launch'

setup(
    name=package_name,
    version='0.0.0',
    packages=[],
    data_files=[
        # REQUIRED marker file
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),

        # REQUIRED package.xml
        ('share/' + package_name, ['package.xml']),

        # 🚀 INSTALL LAUNCH FILES
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.py')),

        # 🚀🚀 INSTALL YAML FILES (THIS WAS THE MISSING PART)
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='aniruddha',
    description='ZED + GPS localization launch files',
    license='Apache License 2.0',
)
