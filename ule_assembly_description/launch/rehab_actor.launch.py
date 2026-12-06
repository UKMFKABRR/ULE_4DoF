"""Rehabilitation clinic with human figures: the ULE on its mount, a seated patient
(Gazebo actor human) strapped in, a still therapist, and the clinic monitor showing
the live joint trajectories of the session (ule_control rehab_monitor).
The alternative with a simple primitive patient is rehab.launch.py.

ros2 launch ule_assembly_description rehab_actor.launch.py [gui:=false] [rviz:=true]
    [patient_mass:=60.0] [monitor:=true]

Starts Gazebo with worlds/rehab_actor_room.world, spawns the ULE (with the patient's
right arm, see urdf/patient_arm_actor.xacro) on the mount pedestal and activates
rehab_trajectory_controller. position_controller is loaded inactive.
Then run the therapy controller:  ros2 run ule_python rehab_controller.py
"""
import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

MOUNT_HEIGHT = '0.65'  # top of the pedestal in rehab_actor_room.world (m)


def robot_nodes(context):
    pkg = get_package_share_directory('ule_assembly_description')
    robot_description = xacro.process_file(
        os.path.join(pkg, 'urdf', 'ule_assembly.xacro'),
        mappings={'patient': 'true', 'patient_model': 'actor',
                  'patient_mass': LaunchConfiguration('patient_mass').perform(context)},
    ).toxml()

    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}])
    spawn = Node(
        package='gazebo_ros', executable='spawn_entity.py', output='screen',
        arguments=['-topic', 'robot_description', '-entity', 'ule_assembly',
                   '-z', MOUNT_HEIGHT, '-timeout', '120'])
    jsb = Node(package='controller_manager', executable='spawner',
               arguments=['joint_state_broadcaster'])
    rehab = Node(package='controller_manager', executable='spawner',
                 arguments=['rehab_trajectory_controller'])
    pos = Node(package='controller_manager', executable='spawner',
               arguments=['position_controller', '--inactive'])
    return [
        rsp, spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[rehab])),
        RegisterEventHandler(OnProcessExit(target_action=rehab, on_exit=[pos])),
    ]


def generate_launch_description():
    pkg = get_package_share_directory('ule_assembly_description')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')),
        launch_arguments={'world': os.path.join(pkg, 'worlds', 'rehab_actor_room.world'),
                          'gui': LaunchConfiguration('gui'),
                          'verbose': 'false'}.items())

    monitor = Node(  # renders the session display shown on the monitor screen
        package='ule_control', executable='rehab_monitor', output='screen',
        condition=IfCondition(LaunchConfiguration('monitor')))

    rviz_node = Node(
        package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz')),
        arguments=['-d', os.path.join(pkg, 'config', 'ule.rviz')],
        parameters=[{'use_sim_time': True}])

    return LaunchDescription([
        AppendEnvironmentVariable('GAZEBO_MODEL_PATH', os.path.dirname(pkg)),
        SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI', ''),
        DeclareLaunchArgument('gui', default_value='true', description='Show Gazebo client'),
        DeclareLaunchArgument('rviz', default_value='false', description='Also start RViz2'),
        DeclareLaunchArgument('monitor', default_value='true',
                              description='Show the session display on the clinic monitor'),
        DeclareLaunchArgument('patient_mass', default_value='60.0',
                              description='Patient body mass (kg); scales the arm load'),
        gazebo,
        OpaqueFunction(function=robot_nodes),
        rviz_node,
        monitor,
    ])
