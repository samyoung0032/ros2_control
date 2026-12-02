import os
import xacro
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    package_share_directory = get_package_share_directory('my_robot_description')
    robot_description_path = os.path.join(
        package_share_directory, 
        'urdf', 
        'my_robot.urdf.xacro')
    robot_description = xacro.process_file(robot_description_path).toxml()

    rviz_path = os.path.join(
        get_package_share_directory('my_robot_description'), 
        'rviz', 
        'robot.rviz')
    state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen', 
        parameters=[{'robot_description': robot_description}]
    )

    joint_state_publisher_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher',
        output='screen',
        parameters=[{'use_gui': True}, 
                    {'robot_description': robot_description}]
    )
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_path]
    )
    return LaunchDescription([
        state_publisher_node, 
        rviz_node,
        joint_state_publisher_node
        ])