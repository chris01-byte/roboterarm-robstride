"""Nachmessen in der Simulation: wie planung_sim.launch.py, dazu die Tiefenkamera-Attrappe.

Die Gegenstände auf dem Tisch setzt das Prüfskript über das Thema sim/gegenstaende.
Es ist kein echter Bus und keine echte Kamera beteiligt.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetParameter
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gleichtakt', default_value='true',
                              description='Die Attrappe gibt die Uhr vor, alle Knoten folgen ihr (use_sim_time)'),
        SetParameter(name='use_sim_time', value=LaunchConfiguration('gleichtakt')),
        DeclareLaunchArgument('physik', default_value='attrappe', choices=['attrappe', 'mujoco'],
                              description='Physik hinter den Motor-Attrappen, siehe sim.launch.py'),
        # Mit physik:=mujoco stehen damit Tisch und Körper aus der Prüfszene auch in der Physik, siehe sim.launch.py
        DeclareLaunchArgument('greifer_geraet', default_value='/tmp/roboterarm_greifer_attrappe',
                              description='Nur mit physik:=mujoco: Pfad für den Servo des Greifers'),
        IncludeLaunchDescription(PathJoinSubstitution([FindPackageShare('roboterarm_bringup'), 'launch',
                                                       'planung_sim.launch.py']),
                                 launch_arguments={'gleichtakt': LaunchConfiguration('gleichtakt'),
                                                   'physik': LaunchConfiguration('physik'),
                                                   'greifer_geraet': LaunchConfiguration('greifer_geraet')}.items()),
        Node(package='roboterarm_nachmessen', executable='tiefe_attrappe', output='screen'),
    ])
