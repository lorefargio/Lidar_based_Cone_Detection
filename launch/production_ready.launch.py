"""Launches the LiDAR perception node.

Defaults come from config/lidar_perception.yaml. Every parameter in that file can be overridden from
the command line, e.g.:

    ros2 launch lidar_perception production_ready.launch.py clustering_algorithm:=dbscan debug:=true
"""
import os

import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

DEFAULTS_FILE = os.path.join(get_package_share_directory('lidar_perception'), 'config', 'lidar_perception.yaml')


def load_defaults():
    with open(DEFAULTS_FILE, encoding='utf-8') as f:
        return yaml.safe_load(f)['/**']['ros__parameters']


def default_extrinsics_file():
    try:
        share = get_package_share_directory('lidar_camera_calibration')
    except PackageNotFoundError:
        return ''
    return os.path.join(share, 'config', 'extrinsics.yaml')


def convert(text, default):
    """Converts a launch argument to the type of its default value."""
    if isinstance(default, bool):
        if text.lower() not in ('true', 'false'):
            raise ValueError(f"expected true or false, got '{text}'")
        return text.lower() == 'true'
    return type(default)(text)


def launch_setup(context):
    parameters = {}
    for name, default in load_defaults().items():
        try:
            parameters[name] = convert(LaunchConfiguration(name).perform(context), default)
        except ValueError as error:
            raise RuntimeError(f'Invalid value for {name}: {error}') from error
    parameters['use_sim_time'] = convert(LaunchConfiguration('use_sim_time').perform(context), False)

    actions = []
    sources = [parameters]
    extrinsics = LaunchConfiguration('extrinsics_file').perform(context)
    if extrinsics:
        sources.insert(0, extrinsics)
    else:
        actions.append(LogInfo(msg='No extrinsics file: the LiDAR node uses the nominal mounting.'))

    actions.append(Node(
        package='lidar_perception',
        executable='perception_node',
        name='lidar_perception_node',
        output='screen',
        parameters=sources,
    ))
    return actions


def generate_launch_description():
    arguments = [DeclareLaunchArgument(name, default_value=str(value)) for name, value in load_defaults().items()]
    return LaunchDescription(arguments + [
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('extrinsics_file', default_value=default_extrinsics_file(),
                              description='YAML with extrinsic_rotation and extrinsic_translation'),
        OpaqueFunction(function=launch_setup),
    ])
