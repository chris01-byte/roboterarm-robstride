"""Nachmessen in der Simulation: wie planung_sim.launch.py, dazu die Tiefenkamera-Attrappe.

Die Gegenstände auf dem Tisch setzt das Prüfskript über das Thema sim/gegenstaende.
Es ist kein echter Bus und keine echte Kamera beteiligt.
"""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        IncludeLaunchDescription(PathJoinSubstitution([FindPackageShare('roboterarm_bringup'), 'launch',
                                                       'planung_sim.launch.py'])),
        Node(package='roboterarm_nachmessen', executable='tiefe_attrappe', output='screen'),
    ])
