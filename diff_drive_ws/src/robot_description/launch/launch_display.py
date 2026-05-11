import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.actions import Node
from launch.substitutions import Command


def generate_launch_description():

    # ── Paths ──────────────────────────────────────────────────────────────
    pkg_description = get_package_share_directory('robot_description')

    urdf_path       = os.path.join(pkg_description, 'urdf', 'jazzy_bot.urdf.xacro')
    rviz_config_path= os.path.join(pkg_description, 'rviz',  'urdf_config.rviz')

    # ── Robot Description (process xacro at launch-time) ───────────────────
    robot_description = ParameterValue(
        Command(['xacro ', urdf_path]),
        value_type=str
    )

    # ── Nodes ──────────────────────────────────────────────────────────────
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}]
    )

    joint_state_publisher_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        output='screen'
    )

    rviz2_node = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        arguments=['-d', rviz_config_path]
    )

    return LaunchDescription([
        robot_state_publisher_node,
        joint_state_publisher_gui_node,
        rviz2_node,
    ])