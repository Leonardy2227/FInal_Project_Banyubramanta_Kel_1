from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    serial_port_arg = DeclareLaunchArgument(
        'serial_port',
        default_value='/dev/ttyUSB0',
        description='Serial port connected to STM32 (e.g. /dev/ttyUSB0 or /dev/ttyACM0)',
    )
    baud_rate_arg = DeclareLaunchArgument(
        'baud_rate',
        default_value='115200',
        description='Serial baud rate',
    )

    return LaunchDescription([
        serial_port_arg,
        baud_rate_arg,
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            output='screen',
        ),
        Node(
            package='controller',
            executable='xy_controller_node',
            name='xy_controller_node',
            output='screen',
            parameters=[
                {'x_button_index': 2},
                {'y_button_index': 3},
                {'serial_port': LaunchConfiguration('serial_port')},
                {'baud_rate': LaunchConfiguration('baud_rate')},
            ],
        ),
    ])
