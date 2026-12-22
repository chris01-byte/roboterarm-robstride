"""Der Knoten der Motor-Attrappe mit MuJoCo als Physik.

Derselbe Knoten roboterarm_attrappe wie mit der Attrappe: dieselben CAN-Themen, dieselben Themen und
Dienste unter sim/, derselbe Takt. Nur die Armklasse ist MujocoArm. Gestartet wird er über das
Programm attrappe_mujoco, siehe attrappe_mujoco.py.

Mit dem Parameter ansicht (Startargument ansicht:=true) öffnet er ein Fenster mit dem Arm, siehe ansicht.py.
"""
import mujoco
from roboterarm_robstride import protocol as p
from roboterarm_sim import fake_bus_node

from .arm import MujocoArm

LINKS = '\n'.join(['Physik', 'Strom', 'Bus', 'Motoren in Run', 'Nutzlast', 'Zeit'])


class MujocoBusNode(fake_bus_node.FakeBusNode):
    ARM = MujocoArm
    INHALT = 'nur der Arm'
    ANSICHT = {}            # Blickwinkel des Fensters, siehe Ansicht

    def __init__(self):
        super().__init__()
        self.get_logger().info(f'Dahinter rechnet MuJoCo {mujoco.__version__}: {self.INHALT}.')
        self.declare_parameter('ansicht', False)
        self.ansicht = None
        if self.get_parameter('ansicht').value:
            from .ansicht import Ansicht
            self.ansicht = Ansicht(self.arm, self.lock, self.ansicht_texte, **self.ANSICHT)
            self.get_logger().info('Ansicht offen. Nur zum Ansehen, nicht für Prüfungen.')

    def ansicht_texte(self):
        arm = self.arm
        laufend = sum(1 for m in arm.motors if m.mode == p.MODE_RUN)
        return LINKS, '\n'.join(['MuJoCo hinter der CAN-Attrappe',
                                 'ein' if all(m.powered for m in arm.motors) else 'aus',
                                 'verbunden' if arm.bus_connected else 'getrennt',
                                 f'{laufend} von {len(arm.motors)}', f'{arm.payload:.2f} kg', f'{arm.time:.1f} s'])

    def destroy_node(self):
        if self.ansicht is not None:
            self.ansicht.schliessen()
        super().destroy_node()


def main():
    fake_bus_node.main(MujocoBusNode)
