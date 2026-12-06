import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, RegisterEventHandler,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('ule_assembly_description')
    robot_description = xacro.process_file(
        os.path.join(pkg, 'urdf', 'ule_assembly.xacro')).toxml()

    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')),
        launch_arguments={'gui': gui, 'verbose': 'false'}.items())

    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}])

    spawn = Node(
        package='gazebo_ros', executable='spawn_entity.py', output='screen',
        arguments=['-topic', 'robot_description', '-entity', 'ule_assembly'])

    jsb = Node(package='controller_manager', executable='spawner',
               arguments=['joint_state_broadcaster'])
    pos = Node(package='controller_manager', executable='spawner',
               arguments=['position_controller'])

    rviz_node = Node(
        package='rviz2', executable='rviz2', condition=IfCondition(rviz),
        arguments=['-d', os.path.join(pkg, 'config', 'ule.rviz')],
        parameters=[{'use_sim_time': True}])

    return LaunchDescription([
        # Let Gazebo resolve package://ule_assembly_description meshes locally and
        # skip the (slow, blocking) online model database.
        AppendEnvironmentVariable('GAZEBO_MODEL_PATH', os.path.dirname(pkg)),
        SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI', ''),
        DeclareLaunchArgument('gui', default_value='true', description='Show Gazebo client'),
        DeclareLaunchArgument('rviz', default_value='false', description='Also start RViz2'),
        gazebo, rsp, spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[pos])),
        rviz_node,
    ])
