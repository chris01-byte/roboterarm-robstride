"""Der Knoten der Motor-Attrappe mit MuJoCo als Physik.

Derselbe Knoten roboterarm_attrappe wie mit der Attrappe: dieselben CAN-Themen, dieselben Themen und
Dienste unter sim/, derselbe Takt. Nur die Armklasse ist MujocoArm. Gestartet wird er über das
Programm attrappe_mujoco, siehe attrappe_mujoco.py.
"""
from roboterarm_sim import fake_bus_node

from .arm import MujocoArm


class MujocoBusNode(fake_bus_node.FakeBusNode):
    ARM = MujocoArm


def main():
    fake_bus_node.main(MujocoBusNode)
