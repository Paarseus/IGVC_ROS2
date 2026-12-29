"""Launch the Web UI controlled raw Bronze MCAP recorder."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'output_directory', default_value='data_logger/data/bronze'),
        DeclareLaunchArgument(
            'web_bind_address', default_value='127.0.0.1'),
        DeclareLaunchArgument('web_port', default_value='8080'),
        DeclareLaunchArgument(
            'sensor_timeout_seconds', default_value='2.0'),
        Node(
            package='avros_data_logger',
            executable='avros_bronze_recorder',
            name='avros_bronze_recorder',
            output='screen',
            parameters=[PathJoinSubstitution([
                FindPackageShare('avros_data_logger'),
                'config',
                'auto.yaml',
            ]), {
                'output_directory': LaunchConfiguration('output_directory'),
                'web_bind_address': LaunchConfiguration('web_bind_address'),
                'web_port': LaunchConfiguration('web_port'),
                'sensor_timeout_seconds': LaunchConfiguration(
                    'sensor_timeout_seconds'),
            }],
        ),
    ])

