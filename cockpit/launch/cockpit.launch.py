from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='cockpit',
            executable='front_cam_node',
            name='cockpit_front_cam',
            output='screen',
            parameters=[
                {
                    'input_topic': '/truck0/camera0',
                    'output_topic': '/cockpit_front_CAM',
                    'window_name': 'Cockpit Front Camera',
                }
            ],
        ),
    ])


