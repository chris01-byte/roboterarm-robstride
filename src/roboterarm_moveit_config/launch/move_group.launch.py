"""MoveIt für den Arm: Bahnplanung mit Pilz, OMPL als Ausweg.

Startet nur die Planung. Ob ein Plan ausgeführt wird, entscheidet der Aufrufer.
Bahnen gehen an arm_controller und werden nur ausgeführt, wenn die Hardware
und der Bahnregler vorher von einer Person freigegeben wurden.
"""
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def moveit_config():
    return (MoveItConfigsBuilder('roboterarm', package_name='roboterarm_moveit_config')
            .robot_description(file_path='config/roboterarm.urdf.xacro')
            .robot_description_semantic(file_path='config/roboterarm.srdf')
            .robot_description_kinematics(file_path='config/kinematics.yaml')
            .joint_limits(file_path='config/joint_limits.yaml')
            .pilz_cartesian_limits(file_path='config/pilz_cartesian_limits.yaml')
            .trajectory_execution(file_path='config/moveit_controllers.yaml')
            .planning_pipelines(pipelines=['pilz_industrial_motion_planner', 'ompl'],
                                default_planning_pipeline='pilz_industrial_motion_planner')
            .planning_scene_monitor(publish_robot_description=False, publish_robot_description_semantic=True)
            .to_moveit_configs())


def generate_launch_description():
    config = moveit_config()
    return LaunchDescription([
        Node(package='moveit_ros_move_group', executable='move_group', output='screen',
             parameters=[config.to_dict(), {'publish_planning_scene_hz': 10.0}]),
    ])
