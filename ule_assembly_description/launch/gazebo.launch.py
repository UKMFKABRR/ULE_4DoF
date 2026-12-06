"""Simulate the exoskeleton in Gazebo (Fortress) with ros2_control.

ROS 2 port of gazebo.launch + controller.launch. Starts Gazebo, spawns the
robot, bridges /clock and the Rev1 force/torque sensor, starts
robot_state_publisher and loads joint_state_broadcaster + arm_controller.

    ros2 launch ule_assembly_description gazebo.launch.py
    ros2 launch ule_assembly_description gazebo.launch.py headless:=true
    ros2 launch ule_assembly_description gazebo.launch.py rviz:=true
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution, PythonExpression)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare('ule_assembly_description')

    headless = LaunchConfiguration('headless')
    paused = LaunchConfiguration('paused')
    rviz = LaunchConfiguration('rviz')
    world = LaunchConfiguration('world')

    robot_description = ParameterValue(
        Command([
            PathJoinSubstitution([FindExecutable(name='xacro')]), ' ',
            PathJoinSubstitution([pkg_share, 'urdf', 'ule_assembly.urdf.xacro']),
            ' use_sim:=true',
        ]),
        value_type=str,
    )

    # -r: run on start (unless paused), -s: server only (headless), -v 2: warnings
    gz_args = [
        PythonExpression(["'' if '", paused, "' == 'true' else '-r '"]),
        PythonExpression(["'-s ' if '", headless, "' == 'true' else ''"]),
        '-v 2 ', world,
    ]

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])),
        launch_arguments={'gz_args': gz_args}.items(),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=['-topic', 'robot_description', '-name', 'ule_assembly',
                   '-allow_renaming', 'true'],
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
            '/Rev1_sensor_topic@geometry_msgs/msg/Wrench[ignition.msgs.Wrench',
        ],
    )

    joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    arm_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['arm_controller', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', PathJoinSubstitution([pkg_share, 'rviz', 'urdf.rviz'])],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false',
                              description='Run Gazebo without its GUI'),
        DeclareLaunchArgument('paused', default_value='false',
                              description='Start the simulation paused'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Also open RViz2'),
        DeclareLaunchArgument(
            'world',
            default_value=PathJoinSubstitution([pkg_share, 'worlds', 'ule_empty.sdf']),
            description='Gazebo world file'),

        gazebo,
        bridge,
        robot_state_publisher,
        spawn,
        # Controllers are loaded once the robot (and its controller_manager) exists
        RegisterEventHandler(OnProcessExit(target_action=spawn,
                                           on_exit=[joint_state_broadcaster])),
        RegisterEventHandler(OnProcessExit(target_action=joint_state_broadcaster,
                                           on_exit=[arm_controller])),
        rviz_node,
    ])
