"""Der Knoten der Motor-Attrappe mit MuJoCo als Physik.

Derselbe Knoten roboterarm_attrappe wie mit der Attrappe: dieselben CAN-Themen, dieselben Themen und
Dienste unter sim/, derselbe Takt. Nur die Armklasse ist MujocoArm. Gestartet wird er über das
Programm attrappe_mujoco, siehe attrappe_mujoco.py.

Mit dem Parameter ansicht (Startargument ansicht:=true) öffnet er den passiven Viewer von MuJoCo und
zeigt den Arm, wie ihn die Physik gerade rechnet. Das braucht einen Bildschirm und ist nur zum Ansehen,
nie für Prüfungen: Das Zeichnen kostet Rechenzeit neben der zeitkritischen Simulation.
"""
import os
import threading
import time

from roboterarm_robstride import protocol as p
from roboterarm_sim import fake_bus_node

from .arm import MujocoArm

AUFFRISCHEN_S = 1.0 / 30.0      # so oft übernimmt die Ansicht den Zustand der Physik


class MujocoBusNode(fake_bus_node.FakeBusNode):
    ARM = MujocoArm

    def __init__(self):
        super().__init__()
        self.declare_parameter('ansicht', False)
        self.ansicht = None
        if self.get_parameter('ansicht').value:
            self.ansicht_oeffnen()

    def ansicht_oeffnen(self):
        # Ohne nutzbare Grafikkarte zeichnet Mesa in Software (llvmpipe) und nähme sonst alle Kerne.
        os.environ.setdefault('LP_NUM_THREADS', '4')
        import mujoco
        import mujoco.viewer
        self._mujoco = mujoco
        # Eigene Kopie des Zustands für das Fenster: Die Physik wartet nie auf das Zeichnen.
        self._ansicht_daten = mujoco.MjData(self.arm.model)
        mujoco.mj_copyData(self._ansicht_daten, self.arm.model, self.arm.data)
        self.ansicht = mujoco.viewer.launch_passive(self.arm.model, self._ansicht_daten,
                                                    show_left_ui=False, show_right_ui=False)
        with self.ansicht.lock():
            self.ansicht.opt.geomgroup[0] = 0                 # Kollisionskörper aus, nur die Netze der CAD
            self.ansicht.cam.lookat[:] = (0.15, 0.0, -0.25)
            self.ansicht.cam.distance = 1.6
            self.ansicht.cam.azimuth = 150.0
            self.ansicht.cam.elevation = -15.0
        self._links = '\n'.join(['Physik', 'Strom', 'Bus', 'Motoren in Run', 'Nutzlast', 'Zeit'])
        self._oben_links = mujoco.mjtGridPos.mjGRID_TOPLEFT
        # Eigener Faden statt eines Timers im Executor: Wartet sync() auf das Zeichnen, stünde sonst
        # die Physik still, während der Treiber weiter Sollwerte schickt.
        threading.Thread(target=self.ansicht_schleife, daemon=True, name='ansicht').start()
        self.get_logger().info('Ansicht offen. Nur zum Ansehen, nicht für Prüfungen.')

    def ansicht_schleife(self):
        while self.ansicht is not None and self.ansicht.is_running():
            beginn = time.monotonic()
            try:
                self.ansicht_auffrischen()
            except Exception as fehler:                    # Herunterfahren: Fenster oder Kontext schon weg
                self.get_logger().warning(f'Ansicht angehalten: {fehler}')
                return
            time.sleep(max(0.0, AUFFRISCHEN_S - (time.monotonic() - beginn)))

    def ansicht_auffrischen(self):
        if self.ansicht is None or not self.ansicht.is_running():
            return
        with self.lock:                                     # nur kopieren, das geht schnell
            arm = self.arm
            self._mujoco.mj_copyData(self._ansicht_daten, arm.model, arm.data)
            laufend = sum(1 for m in arm.motors if m.mode == p.MODE_RUN)
            rechts = '\n'.join(['MuJoCo hinter der CAN-Attrappe',
                                'ein' if all(m.powered for m in arm.motors) else 'aus',
                                'verbunden' if arm.bus_connected else 'getrennt',
                                f'{laufend} von {len(arm.motors)}',
                                f'{arm.payload:.2f} kg',
                                f'{arm.time:.1f} s'])
        self.ansicht.set_texts((None, self._oben_links, self._links, rechts))
        self.ansicht.sync()                                 # zeichnen ohne die Sperre der Physik
        with self.lock:
            # Anstoßen mit der Maus wirkt nur, solange es aktiv ist; danach bleibt keine Kraft stehen.
            if self.ansicht.perturb.active:
                arm.data.xfrc_applied[:] = self._ansicht_daten.xfrc_applied
            else:
                arm.data.xfrc_applied[:] = 0.0

    def destroy_node(self):
        ansicht, self.ansicht = self.ansicht, None          # hält auch die Schleife der Ansicht an
        if ansicht is not None:
            ansicht.close()
        super().destroy_node()


def main():
    fake_bus_node.main(MujocoBusNode)
