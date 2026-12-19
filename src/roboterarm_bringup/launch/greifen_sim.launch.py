"""Greifen in der Simulation: wie nachmessen_sim.launch.py, dazu Greifer-Attrappe und Greifer-Treiber.

Die Attrappe ist ein XL330 an einem Pseudo-Terminal. Der Treiber öffnet es wie den
echten USB-Adapter. Die Gegenstände setzt das Prüfskript über sim/gegenstaende_setzen,
die Attrappe meldet auf sim/gegenstaende, wo sie wirklich sind.

Der Greifer startet ohne Moment. Freigabe und Referenzfahrt sind Schritte einer Person.
Es ist kein echter Bus, keine echte Kamera und kein echter Servo beteiligt.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    device = LaunchConfiguration('greifer_geraet')
    return LaunchDescription([
        DeclareLaunchArgument('greifer_geraet', default_value='/tmp/roboterarm_greifer_attrappe'),
        IncludeLaunchDescription(PathJoinSubstitution([FindPackageShare('roboterarm_bringup'), 'launch',
                                                       'nachmessen_sim.launch.py'])),
        Node(package='roboterarm_greifer', executable='greifer_attrappe', output='screen',
             parameters=[{'geraet': device}]),
        Node(package='roboterarm_greifer', executable='greifer', output='screen',
             parameters=[{'geraet': device}]),
    ])
