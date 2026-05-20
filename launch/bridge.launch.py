from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import os


def generate_launch_description():
    params = os.path.join(
        get_package_share_directory('pf_mavlink_bridge'),
        'config', 'bridge.yaml')

    return LaunchDescription([
        Node(
            package='pf_mavlink_bridge',
            executable='pf_mavlink_bridge_node',
            name='pf_mavlink_bridge',
            parameters=[params],
            output='screen',
            emulate_tty=True,
        ),
    ])
