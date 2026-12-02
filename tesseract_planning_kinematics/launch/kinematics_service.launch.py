from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'monitored_namespace', default_value='revised_planning_server',
            description='monitor namespace of the planning server whose environment is copied'),
        Node(
            package='tesseract_planning_kinematics',
            executable='kinematics_service',
            name='planning_kinematics',
            output='screen',
            parameters=[{'monitored_namespace': LaunchConfiguration('monitored_namespace')}],
        ),
    ])
