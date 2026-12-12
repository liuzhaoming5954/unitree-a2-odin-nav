import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('a2_arm_bridge')
    default_params = os.path.join(pkg_share, 'config', 'arm_params.yaml')

    sim_arg = DeclareLaunchArgument(
        'simulation_mode',
        default_value='false',
        description='Run a2_arm_bridge with internal mock kinematics (no CAN hardware)',
    )
    can_port_arg = DeclareLaunchArgument(
        'can_port',
        default_value='can_piper',
        description='SocketCAN netdev interface name for PiPER arm',
    )
    piper_ns_arg = DeclareLaunchArgument(
        'piper_ns',
        default_value='/piper',
        description='Namespace for piper_single_ctrl node',
    )
    gripper_exist_arg = DeclareLaunchArgument(
        'gripper_exist',
        default_value='true',
        description='Whether PiPER gripper is installed',
    )
    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params,
        description='YAML parameters file for a2_arm_bridge',
    )
    presets_file_arg = DeclareLaunchArgument(
        'presets_file',
        default_value='',
        description='Robot-local YAML storing preset postures taught from the web console '
                    '(empty disables saving)',
    )

    piper_node = Node(
        package='piper',
        executable='piper_single_ctrl',
        namespace='piper',
        name='piper_ctrl_single_node',
        output='screen',
        condition=UnlessCondition(LaunchConfiguration('simulation_mode')),
        parameters=[{
            'can_port': LaunchConfiguration('can_port'),
            'auto_enable': False,
            'exit_on_can_loss': False,
            'gripper_exist': LaunchConfiguration('gripper_exist'),
            'gripper_val_mutiple': 1,
        }],
    )

    bridge_node = Node(
        package='a2_arm_bridge',
        executable='a2_arm_bridge',
        name='a2_arm_bridge',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'can_port': LaunchConfiguration('can_port'),
                'piper_ns': LaunchConfiguration('piper_ns'),
                'simulation_mode': LaunchConfiguration('simulation_mode'),
                'presets_file': LaunchConfiguration('presets_file'),
            },
        ],
    )

    return LaunchDescription([
        sim_arg,
        can_port_arg,
        piper_ns_arg,
        gripper_exist_arg,
        params_file_arg,
        presets_file_arg,
        piper_node,
        bridge_node,
    ])
