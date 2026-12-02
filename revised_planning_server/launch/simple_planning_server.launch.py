"""Start only the revised planning server for a robot given by launch arguments.

This launch file starts neither ros2_control nor robot_state_publisher, and has
no robot specific defaults. File arguments accept a package:// URI or a
filesystem path.
"""

import os
import shlex
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro

TESSERACT_NAMESPACE = 'https://github.com/tesseract-robotics/tesseract'
PACKAGE_PREFIX = 'package://'
FILE_PREFIX = 'file://'

# Tesseract matches the literal attribute name 'tesseract:make_convex'.
ET.register_namespace('tesseract', TESSERACT_NAMESPACE)


def _resolve_path(uri):
    if uri.startswith(PACKAGE_PREFIX):
        package_name, _, relative_path = uri[len(PACKAGE_PREFIX):].partition('/')
        return os.path.join(get_package_share_directory(package_name), relative_path)
    if uri.startswith(FILE_PREFIX):
        return uri[len(FILE_PREFIX):]
    return uri


def _resource_url(uri):
    # Tesseract resolves package:// and file:// URLs through its resource locator.
    if uri.startswith((PACKAGE_PREFIX, FILE_PREFIX)):
        return uri
    return FILE_PREFIX + os.path.abspath(uri)


def _parse_xacro_args(xacro_args, initial_positions_file):
    mappings = {}
    for token in shlex.split(xacro_args):
        key, separator, value = token.partition(':=')
        if not separator:
            raise RuntimeError(
                f"Invalid xacro argument '{token}', expected name:=value"
            )
        mappings[key] = value
    if initial_positions_file:
        mappings['initial_positions_file'] = _resolve_path(initial_positions_file)
    return mappings


def _load_xml(uri, mappings):
    path = _resolve_path(uri)
    if path.endswith('.xacro'):
        content = xacro.process_file(path, mappings=mappings).toxml()
    else:
        with open(path, encoding='utf-8') as xml_file:
            content = xml_file.read()
    return ET.fromstring(content.encode('utf-8'))


def _load_robot_description(uri, mappings):
    root = _load_xml(uri, mappings)
    make_convex = f'{{{TESSERACT_NAMESPACE}}}make_convex'
    if make_convex not in root.attrib:
        root.set(make_convex, 'true')
    return ET.tostring(root, encoding='unicode')


def _load_semantic_description(uri, mappings, plugin_configs):
    root = _load_xml(uri, mappings)
    for tag, plugin_uri in plugin_configs:
        if not plugin_uri:
            continue
        for existing in root.findall(tag):
            root.remove(existing)
        root.insert(0, ET.Element(tag, {'filename': _resource_url(plugin_uri)}))
    return ET.tostring(root, encoding='unicode')


def _launch_setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    mappings = _parse_xacro_args(arg('xacro_args'), arg('initial_positions_file'))

    robot_description = {
        'robot_description': ParameterValue(
            _load_robot_description(arg('robot_description_file'), mappings),
            value_type=str,
        )
    }
    robot_description_semantic = {
        'robot_description_semantic': ParameterValue(
            _load_semantic_description(
                arg('robot_description_semantic_file'),
                mappings,
                [
                    (
                        'contact_managers_plugin_config',
                        arg('contact_managers_plugins_file'),
                    ),
                    ('kinematics_plugin_config', arg('kinematics_plugins_file')),
                ],
            ),
            value_type=str,
        )
    }

    return [
        Node(
            package='revised_planning_server',
            executable='revised_planning_server_node',
            name='tesseract_planning_server',
            output='screen',
            parameters=[
                robot_description,
                robot_description_semantic,
                {
                    'monitor_namespace': LaunchConfiguration('monitor_namespace'),
                    'publish_environment': LaunchConfiguration(
                        'publish_environment'
                    ),
                    'cache_size': 5,
                    'cache_refresh_rate': 0.1,
                    'task_composer_config': _resolve_path(
                        arg('task_composer_config')
                    ),
                    'joint_state_topic': LaunchConfiguration('joint_state_topic'),
                },
            ],
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'robot_description_file',
                description='URDF or xacro file of the robot.',
            ),
            DeclareLaunchArgument(
                'robot_description_semantic_file',
                description='SRDF or xacro file of the robot.',
            ),
            DeclareLaunchArgument(
                'initial_positions_file',
                default_value='',
                description=(
                    'Passed to xacro as initial_positions_file:=<path> when set.'
                ),
            ),
            DeclareLaunchArgument(
                'xacro_args',
                default_value='',
                description='Extra xacro arguments, e.g. "ur_type:=ur5e name:=ur".',
            ),
            DeclareLaunchArgument(
                'kinematics_plugins_file',
                default_value='',
                description=(
                    'Tesseract kinematics plugin config. When set, replaces the '
                    'one in the SRDF.'
                ),
            ),
            DeclareLaunchArgument(
                'contact_managers_plugins_file',
                default_value=(
                    'package://tesseract/support/urdf/contact_manager_plugins.yaml'
                ),
                description=(
                    'Tesseract contact manager plugin config. When set, replaces '
                    'the one in the SRDF.'
                ),
            ),
            DeclareLaunchArgument(
                'task_composer_config',
                default_value=(
                    'package://revised_planning_server/config/'
                    'task_composer_plugins.yaml'
                ),
            ),
            DeclareLaunchArgument(
                'monitor_namespace', default_value='revised_planning_server'
            ),
            DeclareLaunchArgument('publish_environment', default_value='false'),
            DeclareLaunchArgument(
                'joint_state_topic',
                default_value='',
                description=(
                    'Joint state topic the environment follows, e.g. /joint_states. '
                    'Empty keeps the initial state.'
                ),
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
