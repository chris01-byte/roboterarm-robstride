"""Aufträge in der Simulation: wie greifen_sim.launch.py, dazu das Programm, das Aufträge annimmt (contracts/auftrag.md).

Mit physik:=mujoco rechnet MuJoCo Arm, Greifer, Fläche und Gegenstände mit echtem Kontakt.
Arm und Greifer starten ohne Freigabe. Freigabe und Referenzfahrt sind Schritte einer Person.
Es ist kein echter Bus, keine echte Kamera und kein echter Servo beteiligt.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetParameter
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    weiter = 'gleichtakt', 'physik', 'greifer_geraet'
    return LaunchDescription([
        DeclareLaunchArgument('greifer_geraet', default_value='/tmp/roboterarm_greifer_attrappe'),
        DeclareLaunchArgument('gleichtakt', default_value='true',
                              description='Die Attrappe gibt die Uhr vor, alle Knoten folgen ihr (use_sim_time)'),
        SetParameter(name='use_sim_time', value=LaunchConfiguration('gleichtakt')),
        DeclareLaunchArgument('physik', default_value='attrappe', choices=['attrappe', 'mujoco'],
                              description='Physik hinter den Motor-Attrappen, siehe sim.launch.py'),
        IncludeLaunchDescription(PathJoinSubstitution([FindPackageShare('roboterarm_bringup'), 'launch', 'greifen_sim.launch.py']),
                                 launch_arguments={name: LaunchConfiguration(name) for name in weiter}.items()),
        Node(package='roboterarm_auftrag', executable='arm', output='screen', respawn=True, respawn_delay=1.0,
             parameters=[{'gehalten_datei': '/tmp/roboterarm_gehalten_sim.json'}]),
    ])
