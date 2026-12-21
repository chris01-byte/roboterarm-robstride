"""Das Fenster mit dem Arm: der passive Viewer von MuJoCo, für den Knoten und für die Vorführung.

Nur zum Ansehen, nie in Prüfungen: Das Zeichnen kostet Rechenzeit neben der zeitkritischen Simulation. Es
braucht einen Bildschirm und eine Grafikkarte.

Das Fenster hat eine eigene Kopie des Zustands und einen eigenen Faden. Die Physik wartet nie auf das
Zeichnen, sonst schickte der Treiber weiter Sollwerte, während der Arm steht, und danach ruckte er.
"""
import os
import threading
import time

AUFFRISCHEN_S = 1.0 / 30.0      # so oft übernimmt die Ansicht den Zustand der Physik


class Ansicht:
    """Zeigt arm (MujocoArm oder MujocoWelt). sperre schützt die Physik, texte() liefert (links, rechts)."""

    def __init__(self, arm, sperre, texte, blick=(0.15, 0.0, -0.25), abstand=1.6, azimut=150.0, hoehe=-15.0,
                 kraefte=False):
        # Ohne nutzbare Grafikkarte zeichnet Mesa in Software (llvmpipe) und nähme sonst alle Kerne.
        os.environ.setdefault('LP_NUM_THREADS', '4')
        import mujoco
        import mujoco.viewer
        self.arm, self.sperre, self.texte, self._mj = arm, sperre, texte, mujoco
        self._daten = mujoco.MjData(arm.model)
        with sperre:
            mujoco.mj_copyData(self._daten, arm.model, arm.data)
        self._fenster = mujoco.viewer.launch_passive(arm.model, self._daten, show_left_ui=False, show_right_ui=False)
        with self._fenster.lock():
            self._fenster.opt.geomgroup[0] = 0                 # Kollisionskörper aus, nur die Netze der CAD
            self._fenster.opt.flags[mujoco.mjtVisFlag.mjVIS_CONTACTFORCE] = kraefte
            self._fenster.cam.lookat[:] = blick
            self._fenster.cam.distance, self._fenster.cam.azimuth, self._fenster.cam.elevation = abstand, azimut, hoehe
        self._faden = threading.Thread(target=self._schleife, daemon=True, name='ansicht')
        self._faden.start()

    def offen(self):
        return self._fenster is not None and self._fenster.is_running()

    def _schleife(self):
        while self.offen():
            beginn = time.monotonic()
            try:
                self._auffrischen()
            except Exception:                                  # Herunterfahren: Fenster schon weg
                return
            time.sleep(max(0.0, AUFFRISCHEN_S - (time.monotonic() - beginn)))

    def _auffrischen(self):
        with self.sperre:                                      # nur kopieren, das geht schnell
            if hasattr(self.arm, 'lenker_stellen'):
                self.arm.lenker_stellen()
            self._mj.mj_copyData(self._daten, self.arm.model, self.arm.data)
            links, rechts = self.texte()
        self._fenster.set_texts((None, self._mj.mjtGridPos.mjGRID_TOPLEFT, links, rechts))
        self._fenster.sync()                                   # zeichnen ohne die Sperre der Physik
        with self.sperre:
            # Anstoßen mit der Maus wirkt nur, solange es aktiv ist; danach bleibt keine Kraft stehen.
            aktiv = self._fenster.perturb.active
            self.arm.data.xfrc_applied[:] = self._daten.xfrc_applied if aktiv else 0.0

    def schliessen(self):
        fenster, self._fenster = self._fenster, None           # hält auch die Schleife an
        if fenster is not None:
            self._faden.join(timeout=2.0)
            fenster.close()
