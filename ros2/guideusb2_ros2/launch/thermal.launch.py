from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='guideusb2_ros2',
            executable='guideusb2_node',
            name='thermal',
            output='screen',
            parameters=[{
                'serial_port': '/dev/ttyACM1',
                'resolution.width': 384,
                'resolution.height': 288,
                'palette': 2,                # iron-red
                'publish_color': True,
                'refit_period_s': 2.0,
                'thermography.emissivity': 95,
                'thermography.range_high': False,
                'thermography.distance': 1,
            }],
        ),
    ])
