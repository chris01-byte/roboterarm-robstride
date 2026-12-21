"""Kalibrierung in der Simulation: Motor-Attrappe mit eingebauten Nullpunktfehlern,
Kamera-Attrappe mit verschobenem Kamerasitz, Treiber, Bahnregler, MoveIt und das Wandbrett.

Beim Start wird kein Motor freigegeben. Es ist kein echter Bus und keine echte Kamera beteiligt.
Die eingebauten Fehler sind Startargumente, damit eine Prüfung sie kennt und vergleichen kann.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

NULLPUNKTE = '[0.3, 0.6, -0.4, 0.5, -0.5, 0.2]'
SITZ_MM = '[3.0, -2.0, 4.0]'
SITZ_GRAD = '[0.8, -0.5, 1.2]'


def generate_launch_description():
    def include(package, name, **arguments):
        return IncludeLaunchDescription(PathJoinSubstitution([FindPackageShare(package), 'launch', name]),
                                        launch_arguments=arguments.items())

    def value(name):
        return ParameterValue(LaunchConfiguration(name), value_type=None)

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('nullpunktfehler_deg', default_value=NULLPUNKTE),
        DeclareLaunchArgument('kamerasitz_fehler_mm', default_value=SITZ_MM),
        DeclareLaunchArgument('kamerasitz_fehler_deg', default_value=SITZ_GRAD),
        DeclareLaunchArgument('wand', default_value='0.6', description='Wand so weit vor der Schulter, in m'),
        DeclareLaunchArgument('gleichtakt', default_value='true',
                              description='Die Attrappe gibt die Uhr vor, alle Knoten folgen ihr (use_sim_time)'),
        SetParameter(name='use_sim_time', value=LaunchConfiguration('gleichtakt')),
        DeclareLaunchArgument('physik', default_value='attrappe', choices=['attrappe', 'mujoco'],
                              description='Physik hinter den Motor-Attrappen, siehe sim.launch.py'),
        include('roboterarm_bringup', 'sim.launch.py', rviz=LaunchConfiguration('rviz'),
                nullpunktfehler_deg=LaunchConfiguration('nullpunktfehler_deg'), gleichtakt=LaunchConfiguration('gleichtakt'),
                physik=LaunchConfiguration('physik')),
        include('roboterarm_moveit_config', 'move_group.launch.py'),
        Node(package='roboterarm_planning', executable='pruefszene', output='screen',
             parameters=[{'tisch': False, 'wand': value('wand')}]),
        Node(package='roboterarm_kalibrierung', executable='gemini_attrappe', output='screen',
             parameters=[{'seat_error_mm': value('kamerasitz_fehler_mm'),
                          'seat_error_deg': value('kamerasitz_fehler_deg')}]),
    ])
