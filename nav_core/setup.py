from setuptools import find_packages, setup

package_name = 'nav_core'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='batman',
    maintainer_email='batman@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'odom_listener = nav_core.odom_listener:main',
            'map_listener = nav_core.map_listener:main',
            'planner_node = nav_core.planner_node:main',
            'occupancy_node = nav_core.cloud_to_grid:main'
        ],
    },
)
