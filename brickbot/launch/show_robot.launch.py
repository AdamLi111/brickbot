"""Display the brickbot robot in rviz."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import (
    Command,
    EqualsSubstitution,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Launch robot_state_publisher, a joint state publisher, and rviz."""
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_jsp',
            default_value='gui',
            choices=['gui', 'jsp', 'none'],
            description='Joint state publisher to use: gui (joint_state_publisher_gui), '
                        'jsp (joint_state_publisher), or none (no joint states are published)',
        ),
        DeclareLaunchArgument(
            'rviz_config',
            default_value='config/show_robot.rviz',
            description='rviz configuration file, relative to the brickbot share directory',
        ),
        DeclareLaunchArgument(
            'robot_config',
            default_value='robot.yaml',
            description='robot configuration file, relative to the brickbot config directory',
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            choices=['true', 'false'],
            description='Whether to start rviz',
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{
                'robot_description': ParameterValue(
                    Command([
                        'xacro ',
                        PathJoinSubstitution(
                            [FindPackageShare('brickbot'), 'urdf', 'robot.urdf.xacro']),
                        ' config_file:=',
                        LaunchConfiguration('robot_config'),
                    ]),
                    value_type=str,
                ),
            }],
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            condition=IfCondition(EqualsSubstitution(LaunchConfiguration('use_jsp'), 'gui')),
        ),
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            condition=IfCondition(EqualsSubstitution(LaunchConfiguration('use_jsp'), 'jsp')),
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=[
                '-d',
                PathJoinSubstitution(
                    [FindPackageShare('brickbot'), LaunchConfiguration('rviz_config')]),
            ],
            condition=IfCondition(LaunchConfiguration('use_rviz')),
        ),
    ])
