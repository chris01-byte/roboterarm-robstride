"""Nur lesen: zeigt die Gelenkwinkel, ohne einen Motor freizugeben.

Mit sim:=true antwortet die Motor-Attrappe. Mit sim:=false muss eine Brücke
zum echten Bus die Themen to_can_bus und from_can_bus bedienen.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import Command, EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    model = PathJoinSubstitution([FindPackageShare('roboterarm_description'), 'urdf', 'roboterarm.urdf.xacro'])
    description = {'robot_description': ParameterValue(Command(['xacro ', model]), value_type=str)}
    return LaunchDescription([
        # Kein gemeinsamer Speicher: Nach einem Absturz bliebe er für die anderen blockiert (docs/netzwerk.md).
        # Zurück zur Vorgabe von Fast DDS: vor dem Start FASTDDS_BUILTIN_TRANSPORTS=DEFAULT setzen.
        SetEnvironmentVariable('FASTDDS_BUILTIN_TRANSPORTS', EnvironmentVariable(
            'FASTDDS_BUILTIN_TRANSPORTS', default_value='UDPv4?sockets_size=4MB')),
        DeclareLaunchArgument('sim', default_value='true', description='Motor-Attrappe statt echtem Bus'),
        DeclareLaunchArgument('rviz', default_value='false', description='RViz mit starten'),
        DeclareLaunchArgument('start_deg', default_value='[0.0, 0.0, 0.0, 0.0, 0.0, 0.0]',
                              description='Anfangsstellung der Attrappe in Grad'),
        Node(package='roboterarm_sim', executable='attrappe', output='screen',
             parameters=[description, {'start_deg': ParameterValue(LaunchConfiguration('start_deg'), value_type=None)}],
             condition=IfCondition(LaunchConfiguration('sim'))),
        Node(package='roboterarm_robstride', executable='lesen', output='screen'),
        Node(package='robot_state_publisher', executable='robot_state_publisher', parameters=[description]),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
