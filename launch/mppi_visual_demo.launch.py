from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    package_share = get_package_share_directory('mppi_controller')
    rviz_config = f'{package_share}/config/mppi_demo.rviz'

    return LaunchDescription([
        Node(
            package='mppi_controller',
            executable='mppi_visual_demo',
            name='mppi_visual_demo',
            output='screen',
        ),
        ExecuteProcess(
            cmd=['rviz2', '-d', rviz_config],
            output='screen',
        ),
    ])
