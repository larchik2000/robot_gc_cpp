from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

def generate_launch_description():
    moveit_config = MoveItConfigsBuilder("my_robot_gc", package_name="robot_moveit_config").to_moveit_configs()
    mtc_node = Node(
        package="robot_gc_cpp_mtc_pick_place",
        executable="mtc_node",
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
        ],
        output="screen",
    )
    return LaunchDescription([mtc_node])