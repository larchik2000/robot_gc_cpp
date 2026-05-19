from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

def generate_launch_description():
    moveit_config = MoveItConfigsBuilder("my_robot_gc", package_name="robot_moveit_config").to_moveit_configs()
    
    return LaunchDescription([
        Node(
            package="robot_moveit_config",
            executable="planing1.py",
            parameters=[moveit_config.to_dict()],
            output="screen",
        )
    ])