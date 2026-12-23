"""Der Arm in der Simulation: Motor-Attrappe, Treiber robstride_ros2 und Regler.

Beim Start wird kein Motor freigegeben. Die Hardware bleibt inaktiv und der
Bahnregler bleibt aus, bis jemand beides ausdrücklich einschaltet: die Hardware über
den Dienst arm/freigeben des Wächters, den Bahnregler über den controller_manager.
Es ist kein echter Bus beteiligt.

Mit gleichtakt:=true (Vorgabe) gibt die Motor-Attrappe die Uhr vor (/clock), und alle Knoten laufen mit
use_sim_time. Ist der Rechner überlastet, läuft alles gemeinsam langsamer. gleichtakt:=false: Wanduhr wie früher.

Mit physik:=mujoco rechnet MuJoCo den Arm hinter den Motor-Attrappen (Paket roboterarm_mujoco).
Vorgabe ist physik:=attrappe. Ist dazu greifer_geraet gesetzt, wie in planung_sim.launch.py und allem darüber,
kommen Greifer, Tisch, Körper des Roboters und Gegenstände in dasselbe Modell.

Mit board:=true gehen alle Rahmen über die Brücke usb_bruecke und ein nachgebildetes USB-Board, wie später mit dem
RobStride-Board am Rechner.
"""
from uuid import uuid4

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from roboterarm_robstride import netz


def generate_launch_description():
    bringup = FindPackageShare('roboterarm_bringup')
    model = PathJoinSubstitution([bringup, 'urdf', 'roboterarm_control.urdf.xacro'])
    description = {'robot_description': ParameterValue(Command(['xacro ', model]), value_type=str)}
    controllers = PathJoinSubstitution([bringup, 'config', 'controllers.yaml'])
    broadcaster = Node(package='controller_manager', executable='spawner', arguments=['joint_state_broadcaster'])
    # nacheinander laden, zwei Lader zugleich stören sich
    arm_controller = RegisterEventHandler(OnProcessExit(target_action=broadcaster, on_exit=[
        Node(package='controller_manager', executable='spawner', arguments=['arm_controller', '--inactive'])]))

    def hinter_dem_board(thema):
        return PythonExpression(["'board/", thema, "' if '", LaunchConfiguration('board'), "' == 'true' else '", thema, "'"])
    attrappe = [description, {'zero_error_deg': ParameterValue(LaunchConfiguration('nullpunktfehler_deg'),
                                                               value_type=None),
                              'gleichtakt': ParameterValue(LaunchConfiguration('gleichtakt'), value_type=bool),
                              'can_tx_topic': hinter_dem_board('to_can_bus'),
                              'can_rx_topic': hinter_dem_board('from_can_bus'),
                              'use_sim_time': False}]        # sie ist die Uhr
    usb = {'geraet': f'/tmp/robstride_board_{uuid4().hex[:8]}'}
    mit_board = IfCondition(LaunchConfiguration('board'))

    def physik(name, greifer=None):
        """Bedingung für ein Programm. greifer: ob greifer_geraet gesetzt sein muss oder leer; None: egal."""
        ausdruck = ["'", LaunchConfiguration('physik'), "' == '" + name + "'"]
        if greifer is not None:
            ausdruck += [" and '", LaunchConfiguration('greifer_geraet'), "' != ''" if greifer else "' == ''"]
        return IfCondition(PythonExpression(ausdruck))
    mujoco = attrappe + [{'ansicht': ParameterValue(LaunchConfiguration('ansicht'), value_type=bool)}]
    return LaunchDescription([
        # Nur auf diesem Rechner erreichbar und ohne gemeinsamen Speicher (docs/netzwerk.md).
        # Rückweg, nur hier in der Simulation: vor dem Start ROBOTERARM_HEIMNETZ=offen setzen.
        *netz.startumgebung(simulation=True),
        DeclareLaunchArgument('rviz', default_value='false', description='RViz mit starten'),
        DeclareLaunchArgument('gleichtakt', default_value='true',
                              description='Die Attrappe gibt die Uhr vor, alle Knoten folgen ihr (use_sim_time)'),
        SetParameter(name='use_sim_time', value=LaunchConfiguration('gleichtakt')),
        DeclareLaunchArgument('nullpunktfehler_deg', default_value='[0.0, 0.0, 0.0, 0.0, 0.0, 0.0]',
                              description='Eingebaute Nullpunktfehler der Motor-Attrappe in Grad'),
        DeclareLaunchArgument('physik', default_value='attrappe', choices=['attrappe', 'mujoco'],
                              description='Physik hinter den Motor-Attrappen: attrappe (Vorgabe) oder mujoco'),
        DeclareLaunchArgument('greifer_geraet', default_value='',
                              description='Nur mit physik:=mujoco: Pfad für den Servo des Greifers. Gesetzt rechnet '
                                          'MuJoCo auch Greifer, Tisch, Körper und Gegenstände.'),
        DeclareLaunchArgument('tisch', default_value='true',
                              description='Nur mit greifer_geraet: ob der Tisch der Prüfszene in der Physik steht'),
        DeclareLaunchArgument('board', default_value='false', choices=['true', 'false'],
                              description='Über die Brücke und ein nachgebildetes USB-Board zu den Motor-Attrappen'),
        Node(package='roboterarm_sim', executable='attrappe', output='screen', parameters=attrappe,
             condition=physik('attrappe')),
        Node(package='roboterarm_sim', executable='usb_board_attrappe', parameters=[usb], condition=mit_board),
        Node(package='roboterarm_robstride', executable='usb_bruecke', output='screen',
             parameters=[usb, {'nur_lesen': False}], condition=mit_board),
        # Derselbe Knoten roboterarm_attrappe, nur rechnet MuJoCo den Arm. Ohne MuJoCo bricht er ab.
        DeclareLaunchArgument('ansicht', default_value='false',
                              description='Nur mit physik:=mujoco: MuJoCo-Fenster mit dem Arm. Braucht einen '
                                          'Bildschirm, nie in Prüfungen.'),
        Node(package='roboterarm_mujoco', executable='attrappe_mujoco', output='screen', parameters=mujoco,
             condition=physik('mujoco', greifer=False)),
        # Motor- und Greifer-Attrappe in einem Programm: Zwei Prozesse können sich kein MuJoCo-Modell teilen.
        Node(package='roboterarm_mujoco', executable='welt_mujoco', output='screen',
             parameters=mujoco + [{'geraet': ParameterValue(LaunchConfiguration('greifer_geraet'), value_type=str),
                                   'tisch': ParameterValue(LaunchConfiguration('tisch'), value_type=bool)}],
             condition=physik('mujoco', greifer=True)),
        # A4: zwischen Treiber und Bus. Ohne ihn erreicht kein Rahmen des Treibers den Bus.
        # Die Ausnahme fürs Heimnetz gibt es nur hier. Eine Startdatei für echte Motoren darf sie nie setzen.
        Node(package='roboterarm_robstride', executable='waechter', output='screen',
             parameters=[{'heimnetz_erlaubt': netz.offen()}]),
        Node(package='robot_state_publisher', executable='robot_state_publisher', parameters=[description]),
        Node(package='controller_manager', executable='ros2_control_node',
             parameters=[description, controllers], output='screen'),
        broadcaster,
        arm_controller,
        Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
