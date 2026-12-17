import os
import xacro
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    my_robot_description = get_package_share_directory('my_robot_description')
    my_robot_bringup = get_package_share_directory('my_robot_bringup')

    robot_description_path = os.path.join(
        my_robot_description,
        'urdf',
        'my_robot.urdf.xacro')
    robot_description = xacro.process_file(robot_description_path).toxml()

    controller_config_path = os.path.join(
        my_robot_bringup,
        'config',
        'my_robot_controllers.yaml'
    )
    rviz_path = os.path.join(
        my_robot_description,
        'rviz',
        'robot.rviz'
    )
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}]
    )

    controller_manager_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[{'robot_description': robot_description}, controller_config_path],
        output='screen',

    )
    joint_state_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager", "/controller_manager",
            "--controller-manager-timeout", "60"
        ],
        output='screen',
    )
    driver_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "diff_drive_controller",
            "--controller-manager", "/controller_manager",
            "--controller-manager-timeout", "60",
        ],
        output='screen',
    )
    arm_controller_spawner = Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "arm_joint_controller",
                "--controller-manager", "/controller_manager",
                "--controller-manager-timeout", "60",
            ],
            output='screen',
        )
    my_controller_spawner = Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "my_arm_controller",
                "--controller-manager", "/controller_manager",
                "--controller-manager-timeout", "60",
            ],
            output='screen',
        )
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_path]
    )
    return LaunchDescription([
        robot_state_publisher_node,
        controller_manager_node,
        joint_state_spawner,
        driver_controller_spawner,
        rviz_node,
        arm_controller_spawner,
        my_controller_spawner
        ])
