import launch
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import LogInfo

def generate_launch_description():
    return LaunchDescription([
        LogInfo(msg="Click 2D Goal Pose in RViz -> robot will cover a 3x3m zone around that point using zigzag"),
        
        Node(
            package='vacuum_coverage_cpp',
            executable='coverage_goal_interceptor',
            name='coverage_goal_interceptor',
            output='screen',
            parameters=[
                {'zone_width': 3.0},
                {'zone_height': 3.0},
                {'robot_width': 0.35},
                {'robot_min_turn_radius': 0.4}
            ]
        )
    ])
