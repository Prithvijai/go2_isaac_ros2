import os

from launch import LaunchDescription
from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory
from launch.substitutions import LaunchConfiguration
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import DeclareLaunchArgument

from launch.actions import AppendEnvironmentVariable
from launch.conditions import IfCondition

import xacro
from ament_index_python.packages import get_package_prefix


def generate_launch_description():
    
    pkg_path = get_package_share_directory('go2_sim')
    world_path = os.path.join(pkg_path, 'worlds', 'empty.sdf')
    go2_description_path = get_package_share_directory('go2_description')
    rviz_path = os.path.join(go2_description_path, 'rviz', 'display.rviz')
    urdf_path = os.path.join(pkg_path, 'urdf', 'go2.urdf.xacro')  

    mesh_path = AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(go2_description_path))
    plugin_path = AppendEnvironmentVariable('GZ_SIM_SYSTEM_PLUGIN_PATH',
                                            os.path.join(get_package_prefix('go2_sim'), 'lib'))

    robot_description = xacro.process_file(urdf_path).toxml()

    use_sim_time = LaunchConfiguration('use_sim_time')
    rviz = LaunchConfiguration('rviz')

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description,
                         'use_sim_time': use_sim_time}],
    )

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
            launch_arguments={
                'gz_args': f'-r -v 3 {world_path}',
                'on_exit_shutdown': 'true'}.items()
        
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-name', 'go2', '-topic', 'robot_description', '-z', '3.0'],
        output='screen',
    )

    rviz_gui = Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_path],
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen',
            condition=IfCondition(rviz),
        )

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen',
    )

    return LaunchDescription([

        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Use /clock (true when running with Isaac Sim / Gazebo)'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Whether to start RViz'),
        mesh_path,
        plugin_path,
        robot_state_publisher,
        gazebo_launch,
        spawn_robot,
        rviz_gui,
        clock_bridge
    ])