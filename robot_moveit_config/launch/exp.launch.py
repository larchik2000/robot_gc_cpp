from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

def generate_launch_description():
    moveit_config = MoveItConfigsBuilder("my_robot_gc", package_name="robot_moveit_config").to_moveit_configs()
    
    # Получаем все параметры
    robot_description = moveit_config.robot_description
    robot_description_semantic = moveit_config.robot_description_semantic
    robot_description_kinematics = moveit_config.robot_description_kinematics
    moveit_config_dict = moveit_config.to_dict()
    
    # Stereo depth node (через ExecuteProcess, а не Node!)
    stereo_depth_node = ExecuteProcess(
        cmd=['python3', '/home/ekaterina_lar/workspace/src/robot_gc_cpp/robot_moveit_config/scripts/stereo_depth_node.py'],
        output='screen',
    )
    
    return LaunchDescription([
        # TF статическое преобразование
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            arguments=["0", "0", "0", "0", "0", "0", "world", "base_link"],
        ),
        
        # Robot State Publisher
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[robot_description],
        ),
        
        # MoveGroup
        Node(
            package="moveit_ros_move_group",
            executable="move_group",
            parameters=[moveit_config_dict],
            output="screen",
        ),
        
        # ROS2 Control Node
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            parameters=[robot_description, 
                       str(moveit_config.package_path / "config" / "ros2_controllers.yaml")],
            output="screen",
        ),
        
        # Spawners для контроллеров
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=["joint_state_broadcaster"],
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=["arm_controller"],
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=["gripper_controller"],
        ),
        
        # RViz
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", str(moveit_config.package_path / "config" / "moveit.rviz")],
            parameters=[robot_description, robot_description_semantic, robot_description_kinematics],
        ),
        
        # Stereo depth node
        stereo_depth_node,
    ])