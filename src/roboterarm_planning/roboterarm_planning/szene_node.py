"""Lädt die Prüfszene in die Planung von MoveIt: Rumpf, Tisch und Boden als Hindernisse.

Nur für die Simulation. Am Roboter kommt das Körpermodell aus dem Roboter-Repo.
"""
import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from . import szene
from .planer import Planer


def main():
    rclpy.init()
    node = Node('roboterarm_pruefszene')
    node.declare_parameter('scene_file', '')
    node.declare_parameter('hub', 0.0)
    try:
        scene = szene.load(node.get_parameter('scene_file').value or None, node.get_parameter('hub').value)
        planer = Planer(node)
        if not planer.apply.wait_for_service(timeout_sec=60.0):
            node.get_logger().error('move_group antwortet nicht, Prüfszene nicht geladen')
            return
        planer.add(scene.obstacles)
        node.get_logger().info(f'Prüfszene geladen: {len(scene.obstacles)} Hindernisse, Tisch {scene.table_top_z:+.3f} m')
    except (KeyboardInterrupt, ExternalShutdownException, RCLError):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
