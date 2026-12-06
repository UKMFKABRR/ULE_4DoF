"""View the exoskeleton in RViz2 and move the joints with sliders.

ROS 2 port of display.launch:
    ros2 launch ule_assembly_description display.launch.py
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare('ule_assembly_description')

    model = LaunchConfiguration('model')
    gui = LaunchConfiguration('gui')
    rviz_config = LaunchConfiguration('rvizconfig')

    robot_description = ParameterValue(
        Command([
            PathJoinSubstitution([FindExecutable(name='xacro')]), ' ', model,
            ' use_sim:=false',
        ]),
        value_type=str,
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'model',
            default_value=PathJoinSubstitution([pkg_share, 'urdf', 'ule_assembly.urdf.xacro']),
            description='Path to the robot xacro file'),
        DeclareLaunchArgument(
            'gui', default_value='true',
            description='Show joint_state_publisher_gui sliders'),
        DeclareLaunchArgument(
            'rvizconfig',
            default_value=PathJoinSubstitution([pkg_share, 'rviz', 'urdf.rviz']),
            description='RViz2 config file'),

        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            condition=IfCondition(gui)),
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            condition=UnlessCondition(gui)),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description}]),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_config],
            output='screen'),
    ])
