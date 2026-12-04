"""Launch file for a2_cmd_vel_bridge (ROS 2).

Receives scalar bridge parameters merged by scripts/lib/robot_profile.py from
robots/a2/robot.yaml (bridge.common -> bridge.native -> bridge.ros2).
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

BRIDGE_PARAMETERS = {
    'cmd_vel_topic': (str, os.environ.get('CMD_VEL_TOPIC', '/cmd_vel')),
    'max_linear_vel': (float, 0.60),
    'min_vx': (float, -0.30),
    'max_vy': (float, 0.30),
    'max_angular_vel': (float, 0.50),
    'cmd_vel_timeout': (float, 0.40),
    'control_rate': (float, 50.0),
    'deadzone': (float, 0.02),
    'network_interface': (str, 'auto'),
    'stand_on_start': (bool, False),
    'simulation_mode': (bool, False),
    'publish_state': (bool, True),
    'climb_gait_id': (int, 5),
    'default_gait_id': (int, 3),
}

_TRUE_WORDS = ('true', '1', 'yes', 'on')
_FALSE_WORDS = ('false', '0', 'no', 'off')


def _to_bool(name, text):
    word = text.lower()
    if word in _TRUE_WORDS:
        return True
    if word in _FALSE_WORDS:
        return False
    raise ValueError(f'{name}: expected a boolean, got {text!r}')


def _to_int(name, text):
    try:
        return int(text, 0)
    except ValueError:
        number = float(text)
        if not number.is_integer():
            raise ValueError(f'{name}: expected an integer, got {text!r}') from None
        return int(number)


def _convert(name, kind, value):
    text = str(value).strip()
    if kind is bool:
        return _to_bool(name, text)
    if kind is int:
        return _to_int(name, text)
    if kind is float:
        return float(text)
    return text


def typed_parameters(context):
    """Convert string launch arguments into declared ROS 2 node parameter types."""
    return {
        name: _convert(name, kind, LaunchConfiguration(name).perform(context))
        for name, (kind, _) in BRIDGE_PARAMETERS.items()
    }


def _launch_bridge(context, *args, **kwargs):
    return [Node(
        package='a2_cmd_vel_bridge',
        executable='a2_cmd_vel_bridge',
        name='a2_cmd_vel_bridge',
        output='screen',
        respawn=True,
        respawn_delay=3.0,
        parameters=[typed_parameters(context)],
    )]


def _default_text(kind, default):
    if kind is bool:
        return 'true' if default else 'false'
    return str(default)


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument(
            name,
            default_value=_default_text(kind, default),
            description=f'a2_cmd_vel_bridge parameter ({kind.__name__})',
        )
        for name, (kind, default) in BRIDGE_PARAMETERS.items()
    ]
    return LaunchDescription([*arguments, OpaqueFunction(function=_launch_bridge)])
