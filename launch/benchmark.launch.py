import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory('sol_pc8_feleves')
    rviz_config = os.path.join(package_share, 'rviz', 'benchmark.rviz')

    return LaunchDescription([
        DeclareLaunchArgument(
            'start_x',
            default_value='1.0',
            description='Start X coordinate in the map frame',
        ),
        DeclareLaunchArgument(
            'start_y',
            default_value='1.0',
            description='Start Y coordinate in the map frame',
        ),
        Node(
            package='sol_pc8_feleves',
            executable='display_map',
            name='display_map',
            output='screen',
        ),
        Node(
            package='sol_pc8_feleves',
            executable='benchmark_node',
            name='benchmark_node',
            parameters=[{
                'start_x_': LaunchConfiguration('start_x'),
                'start_y_': LaunchConfiguration('start_y'),
            }],
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            output='screen',
        ),
    ])
