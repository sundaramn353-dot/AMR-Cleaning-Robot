from setuptools import find_packages, setup

package_name = 'robot_navigation'
import os
from glob import glob

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join("share/", package_name, "launch"), glob("launch/*")),
        (os.path.join("share/", package_name, "config"), glob("config/*")),
        (os.path.join("share/", package_name, "rviz"), glob("rviz/*")),
        (os.path.join("share/", package_name, "behavior_trees"), glob("behavior_trees/*")),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sundar',
    maintainer_email='sundaramn353@example.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'coverage_planner_node = robot_navigation.coverage_planner_node:main',
            'room_manager_node = robot_navigation.room_manager_node:main',
            'coverage_visualizer_node = robot_navigation.coverage_visualizer_node:main',
        ],
    },
)
