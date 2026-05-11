import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.actions import SetRemap

def generate_launch_description():
    pkg_robot_navigation = get_package_share_directory('robot_navigation')
    pkg_nav2_bringup = get_package_share_directory('nav2_bringup')
    
    # Default Paths
    default_map_dir = os.path.join(
        get_package_share_directory('robot_slam'),
        'maps',
        'robot_map',
        'my_map.yaml'
    )
    
    default_param_dir = os.path.join(
        pkg_robot_navigation,
        'config',
        'nav2_params.yaml'
    )
    
    default_bt_xml_dir = os.path.join(
        pkg_robot_navigation,
        'behavior_trees',
        'navigate_to_pose_w_replanning_and_recovery.xml'
    )
    
    default_rviz_config_dir = os.path.join(
        pkg_robot_navigation,
        'rviz',
        'vacuum_coverage.rviz'
    )
    
    # Launch Configurations
    map_yaml_file = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    default_bt_xml_filename = LaunchConfiguration('default_bt_xml_filename')
    rviz_config_file = LaunchConfiguration('rviz_config')
    
    # Launch Arguments
    declare_map_yaml_cmd = DeclareLaunchArgument(
        'map',
        default_value=default_map_dir,
        description='Full path to map yaml file to load'
    )
    
    declare_params_file_cmd = DeclareLaunchArgument(
        'params_file',
        default_value=default_param_dir,
        description='Full path to the ROS2 parameters file to use for all launched nodes'
    )
    
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true'
    )

    declare_bt_xml_cmd = DeclareLaunchArgument(
        'default_bt_xml_filename',
        default_value=default_bt_xml_dir,
        description='Full path to the behavior tree xml file to use'
    )
    
    declare_rviz_config_cmd = DeclareLaunchArgument(
        'rviz_config',
        default_value=default_rviz_config_dir,
        description='Full path to the RViz config file to use'
    )

    # Nav2 Bringup
    nav2_launch_cmd = GroupAction(
        actions=[
            # Remap nav2 cmd_vel to robot's cmd_vel topic
            SetRemap(src='/cmd_vel', dst='/cmd_vel'),
            
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_nav2_bringup, 'launch', 'bringup_launch.py')
                ),
                launch_arguments={
                    'map': map_yaml_file,
                    'params_file': params_file,
                    'use_sim_time': use_sim_time,
                    'default_bt_xml_filename': default_bt_xml_filename,
                }.items(),
            ),
        ]
    )
    
    # RViz2 Node
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config_file],
        parameters=[{'use_sim_time': use_sim_time}]
    )
    
    # Coverage Nodes
    coverage_planner_node = Node(
        package='robot_navigation',
        executable='coverage_planner_node',
        name='coverage_planner_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )
    
    room_manager_node = Node(
        package='robot_navigation',
        executable='room_manager_node',
        name='room_manager_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )
    
    coverage_visualizer_node = Node(
        package='robot_navigation',
        executable='coverage_visualizer_node',
        name='coverage_visualizer_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )

    return LaunchDescription([
        declare_map_yaml_cmd,
        declare_params_file_cmd,
        declare_use_sim_time_cmd,
        declare_bt_xml_cmd,
        declare_rviz_config_cmd,
        nav2_launch_cmd,
        coverage_planner_node,
        room_manager_node,
        coverage_visualizer_node,
        rviz_node,
    ])
