"""Kalibrieren am Wandbrett (B4 und B5): Lagen anfahren, aufnehmen, rechnen, Kalibrierdatei schreiben.

Bewegt den Arm. Es startet nur, wenn eine anwesende Person Hardware und
Bahnregler vorher freigegeben hat; selbst gibt es nichts frei. Jede Bahn
wird geplant, gegen die Szene geprüft und dann genau so gefahren.

    ros2 run roboterarm_kalibrierung kalibrieren --ros-args -p ausgabe:=/pfad/kalibrierung.yaml
"""
import sys

import rclpy
from controller_manager_msgs.srv import ListControllers
from rclpy.node import Node

from roboterarm_planning.planer import Planer
from roboterarm_robstride import netz

from . import aufbau, datei
from .aufnahme import Recorder, deg


def main():
    netz.nur_dieser_rechner()
    rclpy.init()
    node = Node('roboterarm_kalibrieren')
    node.declare_parameter('config_file', '')
    node.declare_parameter('lagen_file', '')
    node.declare_parameter('ausgabe', str(datei.DEFAULT))
    node.declare_parameter('image_topic', 'gemini/color/image_raw')
    log = node.get_logger()
    cfg = aufbau.config(node.get_parameter('config_file').value or None)
    setup = aufbau.Setup(cfg)
    poses_path = node.get_parameter('lagen_file').value or str(aufbau.share('roboterarm_kalibrierung') / 'config' / 'lagen_wand.yaml')
    _, poses = datei.read_poses(poses_path)
    client = node.create_client(ListControllers, 'controller_manager/list_controllers')
    if not client.wait_for_service(timeout_sec=10.0):
        log.error('controller_manager antwortet nicht')
        return 1
    future = client.call_async(ListControllers.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
    states = {c.name: c.state for c in future.result().controller}
    if states.get('arm_controller') != 'active':
        log.error('Der Bahnregler ist nicht aktiv. Erst eine anwesende Person gibt Hardware und Bahnregler frei.')
        return 1
    planer = Planer(node)
    planer.wait(30.0)
    recorder = Recorder(node, planer, setup, node.get_parameter('image_topic').value)
    recorder.spin(1.0)
    a = cfg['aufnahme']
    views = recorder.run(poses, a['stillstand'], a['bilder'], a['vorlauf'], log=log.info)
    if len(views) < 12:
        log.error(f'Nur {len(views)} Aufnahmen, zu wenig für eine Kalibrierung')
        return 1
    result = recorder.solve(views)
    path, backup = datei.write(result, len(views), node.get_parameter('ausgabe').value)
    log.info(f'Restfehler {result.rms_px:.2f} px, Nullpunkte {deg(result.offsets)} Grad')
    log.info(f'Kalibrierdatei {path}' + (f', alte Datei als {backup}' if backup else ''))
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
