"""Knoten usb_board_attrappe: das USB-Board von RobStride zwischen der Brücke und der Motor-Attrappe.

    usb_bruecke <-> Pseudo-Terminal (Parameter geraet) <-> dieser Knoten <-> board/to_can_bus, board/from_can_bus

Jeder Rahmen braucht so lange wie auf der echten Leitung mit 921600 Baud. Der Dienst sim/usb (SetBool) zieht das
USB-Kabel (false) und steckt es wieder ein (true).
"""
import rclpy
from can_msgs.msg import Frame as CanFrame
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_srvs.srv import SetBool

from roboterarm_robstride import netz
from roboterarm_robstride.can_topics import from_msg, to_msg

from .board import Board


class BoardNode(Node):
    def __init__(self):
        super().__init__('usb_board_attrappe',         # nach der Wanduhr, siehe waechter_node.py
                         parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, False)])
        self.declare_parameter('geraet', '/tmp/robstride_board')
        self.zum_bus = self.create_publisher(CanFrame, 'board/to_can_bus', 200)
        self.board = Board(self, gebremst=True, link=self.get_parameter('geraet').value)
        self.create_subscription(CanFrame, 'board/from_can_bus', self.on_bus, 200)
        self.create_service(SetBool, 'sim/usb', self.on_kabel)

    def antwort(self, rahmen):
        """Vom Rechner auf den Bus. Die Antworten der Motoren kommen über on_bus."""
        try:
            self.zum_bus.publish(to_msg(rahmen, self.get_clock().now().to_msg()))
        except RCLError:
            if rclpy.ok():                              # sonst wurde nur beendet, während noch etwas kam
                raise
        return []

    def on_bus(self, msg):
        rahmen = from_msg(msg)
        if rahmen is not None:
            self.board.senden([rahmen])

    def on_kabel(self, request, response):
        self.board.kabel = request.data
        response.success, response.message = True, 'USB-Kabel steckt' if request.data else 'USB-Kabel gezogen'
        return response


def main():
    netz.nur_dieser_rechner()
    rclpy.init()
    node = BoardNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, RCLError):
        pass                    # beendet durch Strg+C oder durch die Startdatei
    finally:
        rclpy.try_shutdown()
        node.board.close()


if __name__ == '__main__':
    main()
