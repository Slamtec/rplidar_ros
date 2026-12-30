#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _check_frequency(context):
    raw = LaunchConfiguration('scan_frequency').perform(context)
    try:
        hz = float(raw)
    except ValueError:
        hz = None
    if hz is None or not 8.0 <= hz <= 12.0:
        raise ValueError(f'C1 scan_frequency must be between 8 and 12 Hz, got {raw!r}')


def generate_launch_description():
    # Keep CLI defaults and the parameter types expected by the driver together.
    settings = [
        ('channel_type', 'serial', str, 'C1 communication channel'),
        ('serial_port', '/dev/ttyUSB0', str, 'Serial device path'),
        ('serial_baudrate', '460800', int, 'C1 serial baud rate'),
        ('frame_id', 'laser', str, 'LaserScan frame ID'),
        ('topic_name', 'scan', str, 'LaserScan topic'),
        ('inverted', 'false', bool, 'Invert the scan direction'),
        ('angle_compensate', 'true', bool, 'Enable angle compensation'),
        ('scan_mode', 'Standard', str, 'Scan mode supported by the lidar'),
        ('scan_frequency', '10.0', float, 'Requested C1 scan frequency in Hz (8 to 12)'),
        ('auto_standby', 'false', bool, 'Stop scanning while there are no subscribers'),
    ]
    arguments = [
        DeclareLaunchArgument(key, default_value=default, description=description)
        for key, default, _, description in settings
    ]
    parameters = {
        key: ParameterValue(LaunchConfiguration(key), value_type=kind)
        for key, _, kind, _ in settings
    }
    return LaunchDescription([
        *arguments,
        OpaqueFunction(function=_check_frequency),
        Node(
            package='rplidar_ros',
            executable='rplidar_node',
            name='rplidar_node',
            parameters=[parameters],
            output='screen',
        ),
    ])

