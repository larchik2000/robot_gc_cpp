from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration,Command
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_lab = get_package_share_directory('robot_gc_cpp_description')
    #xacro_file = os.path.join(pkg_lab, 'urdf', 'my_first_model.urdf')
    xacro_file = os.path.join(pkg_lab, 'urdf','robot_gc_cpp.urdf.xacro')
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        #arguments=['-d', os.path.join(pkg_lab,'config', 'rviz.rviz')],
    )
    joint_state_publisher_gui = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        output='both',
    )
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='both',
        parameters=[
            {'robot_description': Command(['xacro ', LaunchConfiguration('urdf_model')])},
            ]
    )
    
    return LaunchDescription([
        DeclareLaunchArgument(
            'urdf_model',
            default_value=xacro_file,
            description='Full path to the Xacro file'
        ),  
        robot_state_publisher,
        joint_state_publisher_gui,
        rviz
        
    ])