"""Nur lesen: zeigt die Gelenkwinkel, ohne einen Motor freizugeben.

Mit sim:=true antwortet die Motor-Attrappe, mit board:=true dazu über ein nachgebildetes USB-Board. Mit sim:=false
liest die Brücke usb_bruecke die echten Motoren über das RobStride-Board. Sie lässt nur Leseanfragen durch.
"""
from uuid import uuid4

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from roboterarm_robstride import netz


def generate_launch_description():
    model = PathJoinSubstitution([FindPackageShare('roboterarm_description'), 'urdf', 'roboterarm.urdf.xacro'])
    description = {'robot_description': ParameterValue(Command(['xacro ', model]), value_type=str)}
    sim, board = LaunchConfiguration('sim'), LaunchConfiguration('board')

    def hinter_dem_board(thema):
        return PythonExpression(["'board/", thema, "' if '", board, "' == 'true' else '", thema, "'"])

    def bruecke(geraet, bedingung):
        return Node(package='roboterarm_robstride', executable='usb_bruecke', output='screen', condition=bedingung,
                    parameters=[{'geraet': ParameterValue(geraet, value_type=str), 'nur_lesen': True}])
    usb = f'/tmp/robstride_board_{uuid4().hex[:8]}'
    ueber_board = IfCondition(PythonExpression(["'", sim, "' == 'true' and '", board, "' == 'true'"]))
    return LaunchDescription([
        # Nur auf diesem Rechner erreichbar und ohne gemeinsamen Speicher (docs/netzwerk.md).
        *netz.startumgebung(),
        DeclareLaunchArgument('sim', default_value='true', choices=['true', 'false'],
                              description='Motor-Attrappe statt echtem Bus'),
        DeclareLaunchArgument('board', default_value='false', choices=['true', 'false'],
                              description='Nur mit sim:=true: über die Brücke und ein nachgebildetes USB-Board'),
        DeclareLaunchArgument('geraet', default_value='',
                              description='Nur mit sim:=false: Anschluss des RobStride-Boards, zum Beispiel '
                                          '/dev/ttyUSB0. Leer: selbst suchen'),
        DeclareLaunchArgument('rviz', default_value='false', description='RViz mit starten'),
        DeclareLaunchArgument('start_deg', default_value='[0.0, 0.0, 0.0, 0.0, 0.0, 0.0]',
                              description='Anfangsstellung der Attrappe in Grad'),
        Node(package='roboterarm_sim', executable='attrappe', output='screen',
             parameters=[description, {'start_deg': ParameterValue(LaunchConfiguration('start_deg'), value_type=None),
                                       'can_tx_topic': hinter_dem_board('to_can_bus'),
                                       'can_rx_topic': hinter_dem_board('from_can_bus')}],
             condition=IfCondition(sim)),
        Node(package='roboterarm_sim', executable='usb_board_attrappe', parameters=[{'geraet': usb}],
             condition=ueber_board),
        bruecke(usb, ueber_board),
        bruecke(LaunchConfiguration('geraet'), UnlessCondition(sim)),
        Node(package='roboterarm_robstride', executable='lesen', output='screen'),
        Node(package='robot_state_publisher', executable='robot_state_publisher', parameters=[description]),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
