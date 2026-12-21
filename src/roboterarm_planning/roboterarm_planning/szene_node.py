"""Lädt die Prüfszene in die Planung von MoveIt: Körper, Tisch und Boden als Hindernisse.

Den Körper liefert ein Körpermodell (contracts/koerpermodell.md): Parameter koerpermodell, sonst die
Umgebungsvariable ROBOTERARM_KOERPER, sonst das Beispiel. Am Roboter kommt es aus dem Roboter-Repo.
"""
import dataclasses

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
    node.declare_parameter('koerpermodell', '')     # Pfad; leer: ROBOTERARM_KOERPER oder das Beispiel
    node.declare_parameter('arm', '')               # leer: wie in der Prüfszene
    node.declare_parameter('hub', 0.0)
    node.declare_parameter('tisch', True)
    node.declare_parameter('wand', 0.0)         # Wand so weit vor der Schulter, 0 = keine
    try:
        scene = szene.load(node.get_parameter('scene_file').value or None, node.get_parameter('hub').value,
                           node.get_parameter('koerpermodell').value or None, node.get_parameter('arm').value or None)
        bodies = [b for b in scene.obstacles if node.get_parameter('tisch').value or b.name != 'tisch']
        wall = float(node.get_parameter('wand').value)
        if wall > 0:
            bodies.append(szene.Box('wand', (wall + 0.01, 0.0, 0.0), (0.02, 3.0, 4.0)))
        scene = dataclasses.replace(scene, obstacles=tuple(bodies))
        planer = Planer(node)
        if not planer.apply.wait_for_service(timeout_sec=60.0):
            node.get_logger().error('move_group antwortet nicht, Prüfszene nicht geladen')
            return
        planer.add(scene.obstacles)
        node.get_logger().info(f'Prüfszene geladen: {len(scene.obstacles)} Hindernisse: ' + ', '.join(b.name for b in scene.obstacles))
    except (KeyboardInterrupt, ExternalShutdownException, RCLError):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
