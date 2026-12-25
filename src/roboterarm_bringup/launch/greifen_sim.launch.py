"""Greifen in der Simulation: wie nachmessen_sim.launch.py, dazu Greifer-Attrappe und Greifer-Treiber.

Die Attrappe ist ein XL330 an einem Pseudo-Terminal. Der Treiber öffnet es wie den
echten USB-Adapter. Die Gegenstände setzt das Prüfskript über sim/gegenstaende_setzen,
die Attrappe meldet auf sim/gegenstaende, wo sie wirklich sind.

Mit physik:=mujoco rechnet MuJoCo Arm, Greifer, Tisch und Gegenstände in einem Modell mit echtem Kontakt. Die
Greifer-Attrappe steckt dann in demselben Programm wie die Motor-Attrappe, siehe sim.launch.py. Mit ansicht:=true
zeigt ein Fenster die Szene.

Der Greifer startet ohne Moment. Freigabe und Referenzfahrt sind Schritte einer Person.
Es ist kein echter Bus, keine echte Kamera und kein echter Servo beteiligt.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetParameter
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    device = LaunchConfiguration('greifer_geraet')
    return LaunchDescription([
        DeclareLaunchArgument('greifer_geraet', default_value='/tmp/roboterarm_greifer_attrappe'),
        DeclareLaunchArgument('gleichtakt', default_value='true',
                              description='Die Attrappe gibt die Uhr vor, alle Knoten folgen ihr (use_sim_time)'),
        SetParameter(name='use_sim_time', value=LaunchConfiguration('gleichtakt')),
        DeclareLaunchArgument('physik', default_value='attrappe', choices=['attrappe', 'mujoco'],
                              description='Physik hinter den Motor-Attrappen, siehe sim.launch.py'),
        IncludeLaunchDescription(PathJoinSubstitution([FindPackageShare('roboterarm_bringup'), 'launch',
                                                       'nachmessen_sim.launch.py']),
                                 launch_arguments={'gleichtakt': LaunchConfiguration('gleichtakt'),
                                                   'physik': LaunchConfiguration('physik'),
                                                   'greifer_geraet': device}.items()),
        # Greifer-Treiber und Greifer-Attrappe rechnen intern nach der Wanduhr, auch im Gleichtakt.
        Node(package='roboterarm_greifer', executable='greifer_attrappe', output='screen',
             parameters=[{'geraet': device, 'use_sim_time': False}], condition=LaunchConfigurationEquals('physik', 'attrappe')),
        # Jede Simulation beginnt mit einem neuen Greifer, deshalb merkt er sich seine Stellung nur im Speicher.
        Node(package='roboterarm_greifer', executable='greifer', output='screen',
             parameters=[{'geraet': device, 'use_sim_time': False, 'stellung_datei': ''}]),
    ])
