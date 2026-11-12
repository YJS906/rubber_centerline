"""Headless native real_best_rubber, with unchanged PD control and dry-run default."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    def boolean(name):
        text = value(name).lower()
        if text not in ('true', 'false'):
            raise ValueError(name + ' must be true or false')
        return text == 'true'

    drive, simulated = boolean('drive'), boolean('use_sim_time')
    if drive and simulated:
        raise ValueError('drive=true requires real sensor time; use drive=false for bag tests')
    interface = value('command_interface')
    if interface not in ('ackermann', 'twist'):
        raise ValueError('Unknown command interface')
    topic = ('/limo/ack_cmd' if interface == 'ackermann' else '/cmd_vel') if drive else (
        '/rubber_control/test/ack_cmd' if interface == 'ackermann' else '/rubber_control/test/cmd_vel')
    common = dict(use_sim_time=simulated, fixed_frame=value('fixed_frame'), body_frame=value('body_frame'))
    return [
        Node(package='rubber_cone_cpp', executable='cone_node', name='rubber_cone', output='screen',
             parameters=[common, dict(algorithm_config=value('algorithm_config'), scan_topic=value('scan_topic'),
                                      scan_frame=value('scan_frame'), max_processing_hz=float(value('max_processing_hz')))]),
        Node(package='rubber_control', executable='cone_controller', name='rubber_control', output='screen',
             parameters=[value('control_config'), common,
                         dict(base_speed_mps=float(value('speed_mps')), controller=value('controller'),
                              command_interface=interface, command_topic=topic, publish_markers=False)]),
    ]


def generate_launch_description():
    planner = Path(get_package_share_directory('rubber_cone_cpp'))
    control = Path(get_package_share_directory('rubber_control'))
    defaults = dict(drive='false', use_sim_time='false', speed_mps='0.7',
                    command_interface='ackermann', controller='pd', body_frame='base_link', fixed_frame='odom',
                    scan_topic='/scan', scan_frame='', max_processing_hz='20.0',
                    algorithm_config=str(planner / 'config/good_rubber.yaml'),
                    control_config=str(control / 'config/controller.yaml'))
    return LaunchDescription([*[DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()],
                              OpaqueFunction(function=setup)])
