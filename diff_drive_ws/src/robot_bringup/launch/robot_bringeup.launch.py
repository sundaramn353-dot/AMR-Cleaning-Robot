import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro

def generate_launch_description():

    # ── Launch Arguments ───────────────────────────────────────────────────
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        name='use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true'
    )
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    # ── Package Directories ────────────────────────────────────────────────
    pkg_description = get_package_share_directory('robot_description')
    pkg_bringup     = get_package_share_directory('robot_bringup')
    pkg_ros_gz_sim  = get_package_share_directory('ros_gz_sim')

    # ── Paths ──────────────────────────────────────────────────────────────
    urdf_path          = os.path.join(pkg_description, 'urdf',   'jazzy_bot.urdf.xacro')
    gazebo_config_path = os.path.join(pkg_bringup,     'config', 'bridge.yaml')
    rviz_config_path   = os.path.join(pkg_description, 'rviz',   'urdf_config.rviz')
    world_path         = os.path.join(pkg_bringup,     'worlds', 'new_environment.world')

    # ── Process URDF ───────────────────────────────────────────────────────
    robot_description_config = xacro.process_file(urdf_path)
    robot_description = {'robot_description': robot_description_config.toxml()}

    # ── Node 1: Robot State Publisher ─────────────────────────────────────
    # Publishes the robot's URDF so everyone knows the robot shape
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description, {'use_sim_time': use_sim_time}]
    )

    # ── Node 2: Gazebo Sim ─────────────────────────────────────────────────
    # Launches the Gazebo simulation window with your world
    gazebo_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': f'-r {world_path}'
        }.items()
    )

    # ── Node 3: Spawn Robot ────────────────────────────────────────────────
    # Puts your robot into the Gazebo world
    spawn_robot_node = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-topic', 'robot_description',
            '-name',  'jazzy_bot',
            '-allow_renaming', 'true'
        ],
        parameters=[{'use_sim_time': use_sim_time}]
    )

    # ── Node 4: ROS ↔ Gazebo Bridge ───────────────────────────────────────
    # Connects ROS2 topics (/cmd_vel, /scan, /odom) with Gazebo topics
    bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        parameters=[
            {'config_file': gazebo_config_path},
            {'use_sim_time': use_sim_time}
        ]
    )

    return LaunchDescription([
        declare_use_sim_time_cmd,
        robot_state_publisher_node,
        gazebo_sim,
        spawn_robot_node,
        bridge_node,
    ])