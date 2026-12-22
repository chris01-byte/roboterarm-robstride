"""Bahnplanung in der Simulation: Motor-Attrappe, Treiber, Bahnregler, MoveIt und Prüfszene.

Beim Start wird kein Motor freigegeben. Pläne lassen sich jederzeit rechnen,
ausgeführt werden sie erst nach den beiden Freigabeschritten aus der README.
Es ist kein echter Bus beteiligt.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetParameter
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    def include(package, name, **arguments):
        return IncludeLaunchDescription(PathJoinSubstitution([FindPackageShare(package), 'launch', name]),
                                        launch_arguments=arguments.items())
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false', description='RViz mit starten'),
        DeclareLaunchArgument('hub', default_value='0.0', description='So weit ist der Hub abgesenkt, in m'),
        DeclareLaunchArgument('gleichtakt', default_value='true',
                              description='Die Attrappe gibt die Uhr vor, alle Knoten folgen ihr (use_sim_time)'),
        SetParameter(name='use_sim_time', value=LaunchConfiguration('gleichtakt')),
        DeclareLaunchArgument('physik', default_value='attrappe', choices=['attrappe', 'mujoco'],
                              description='Physik hinter den Motor-Attrappen, siehe sim.launch.py'),
        # Mit physik:=mujoco stehen damit Tisch und Körper aus der Prüfszene auch in der Physik, siehe sim.launch.py
        DeclareLaunchArgument('greifer_geraet', default_value='/tmp/roboterarm_greifer_attrappe',
                              description='Nur mit physik:=mujoco: Pfad für den Servo des Greifers'),
        include('roboterarm_bringup', 'sim.launch.py', rviz=LaunchConfiguration('rviz'),
                gleichtakt=LaunchConfiguration('gleichtakt'),
                physik=LaunchConfiguration('physik'),
                greifer_geraet=LaunchConfiguration('greifer_geraet')),
        include('roboterarm_moveit_config', 'move_group.launch.py'),
        Node(package='roboterarm_planning', executable='pruefszene', output='screen',
             parameters=[{'hub': LaunchConfiguration('hub')}]),
    ])
