"""Zeigt das Armmodell in RViz mit Schiebereglern für die sechs Gelenke.

Startet nur die Anzeige. Es wird kein Bus geöffnet und kein Motor angesprochen.
"""
from launch import LaunchDescription
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    model = PathJoinSubstitution([FindPackageShare('roboterarm_description'), 'urdf', 'roboterarm.urdf.xacro'])
    description = ParameterValue(Command(['xacro ', model]), value_type=str)
    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui'),
        Node(package='rviz2', executable='rviz2'),
    ])
