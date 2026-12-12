import os

from launch import LaunchDescription
from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument

from launch.conditions import IfCondition, UnlessCondition

def generate_launch_description():

    pkg_name = get_package_share_directory('go2_description')
    urdf_path = os.path.join(pkg_name, 'urdf', 'go2.urdf')   
    rviz_path = os.path.join(pkg_name, 'rviz', 'display.rviz')

    with open(urdf_path, 'r') as f:
        robot_description = f.read()

    gui = LaunchConfiguration('gui')
    use_sim_time = LaunchConfiguration('use_sim_time')

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description,
                         'use_sim_time': use_sim_time}],
    )

    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        condition=UnlessCondition(gui),
    )

    joint_state_publisher_gui = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        condition=IfCondition(gui),
    )

    rviz_gui = Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_path],
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen',
        )

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true',
                              description='Start joint_state_publisher_gui sliders'),
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='Use /clock (true when running with Isaac Sim / Gazebo)'),

        robot_state_publisher,
        joint_state_publisher,
        joint_state_publisher_gui,
        rviz_gui

    ])
