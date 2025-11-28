from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Declare launch arguments to allow CLI overrides
    args = [
        DeclareLaunchArgument('hz', default_value='60.0'),
        DeclareLaunchArgument('wheel_keywords', default_value="['g27','logitech','wheel']"),
        DeclareLaunchArgument('pedal_keywords', default_value="['fanatec','clubsport','pedal']"),
        DeclareLaunchArgument('joy_frame_id', default_value=''),
        # Disable wheel evdev by default; rely on joystick fallback for steering
        DeclareLaunchArgument('wheel_event', default_value=''),
        DeclareLaunchArgument('pedal_event', default_value=''),
        DeclareLaunchArgument('steer_code', default_value='ABS_X'),
        DeclareLaunchArgument('grab_wheel', default_value='false'),
        DeclareLaunchArgument('steer_deadzone', default_value='0.0'),
        DeclareLaunchArgument('pedal_deadzone', default_value='0.02'),
        # Default to js1 axis 0 based on your working setup
        DeclareLaunchArgument('wheel_js', default_value='/dev/input/js1'),
        DeclareLaunchArgument('wheel_js_axis', default_value='0'),
    ]

    node = Node(
        package='controller_reader',
        executable='controller_reader_node',
        name='controller_reader',
        output='screen',
        parameters=[{
            'hz': LaunchConfiguration('hz'),
            'wheel_keywords': LaunchConfiguration('wheel_keywords'),
            'pedal_keywords': LaunchConfiguration('pedal_keywords'),
            'joy_frame_id': LaunchConfiguration('joy_frame_id'),
            'wheel_event': LaunchConfiguration('wheel_event'),
            'pedal_event': LaunchConfiguration('pedal_event'),
            'steer_code': LaunchConfiguration('steer_code'),
            'grab_wheel': LaunchConfiguration('grab_wheel'),
            'steer_deadzone': LaunchConfiguration('steer_deadzone'),
            'pedal_deadzone': LaunchConfiguration('pedal_deadzone'),
            'wheel_js': LaunchConfiguration('wheel_js'),
            'wheel_js_axis': LaunchConfiguration('wheel_js_axis'),
        }]
    )

    return LaunchDescription(args + [node])
