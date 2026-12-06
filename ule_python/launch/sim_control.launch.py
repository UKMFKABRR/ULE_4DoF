"""Gazebo simulation + control system in one command.

Starts the Gazebo simulation (ule_assembly_description/gazebo.launch.py),
the joint_commander node and the control panel GUI.

    ros2 launch ule_python sim_control.launch.py
    ros2 launch ule_python sim_control.launch.py headless:=true gui:=false
    ros2 launch ule_python sim_control.launch.py demo:=sine
    ros2 launch ule_python sim_control.launch.py demo:=pose
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('ule_assembly_description'), 'launch', 'gazebo.launch.py'])),
        launch_arguments={
            'headless': LaunchConfiguration('headless'),
            'rviz': LaunchConfiguration('rviz'),
        }.items(),
    )

    sim_time = {'use_sim_time': True}

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false',
                              description='Run Gazebo without its GUI'),
        DeclareLaunchArgument('rviz', default_value='false', description='Also open RViz2'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='Open the control panel'),
        DeclareLaunchArgument('demo', default_value='none',
                              description='none | sine | pose'),
        DeclareLaunchArgument('max_velocity', default_value='1.5',
                              description='Setpoint speed limit (rad/s)'),

        sim,
        Node(package='ule_python', executable='joint_commander', output='screen',
             parameters=[sim_time,
                         {'max_velocity': LaunchConfiguration('max_velocity')}]),
        Node(package='ule_python', executable='gui', output='screen',
             condition=IfCondition(LaunchConfiguration('gui'))),
        Node(package='ule_python', executable='sine_test', output='screen',
             parameters=[sim_time],
             condition=LaunchConfigurationEquals('demo', 'sine')),
        Node(package='ule_python', executable='pose_teleop', output='screen',
             condition=LaunchConfigurationEquals('demo', 'pose')),
    ])
