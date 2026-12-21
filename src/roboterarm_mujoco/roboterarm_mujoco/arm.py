"""MujocoArm: der Arm der Motor-Attrappe mit MuJoCo als Physik. Gleiche Schnittstelle wie FakeArm.

Von FakeArm bleiben Motoren, Protokoll, Überwachung, Nullpunktfehler und Prüfstand (Strom, Bus,
Fehler, Nutzlast). Ersetzt ist nur die Bewegung: MuJoCo rechnet alle Glieder gekoppelt, mit
Reibung, Rotorträgheit und Anschlägen.

Das Moment jedes Gelenks kommt fertig aus FakeMotor.drive_torque(): MIT-Gesetz, Betriebsart,
Überwachung und Momentgrenze stehen nur dort. MuJoCo bekommt es über qfrc_applied und hat kein
eigenes Regelgesetz. Ohne Strom, mit Fehler oder getrenntem Bus geben die Motoren kein Moment ab,
und der Arm fällt gekoppelt.

gravity_and_inertia() bleibt die Rechnung der Attrappe. Die Prüfungen vergleichen MuJoCo damit.
"""
import mujoco
import numpy as np

from roboterarm_sim.arm import FakeArm

from . import modell


class MujocoInstabil(RuntimeError):
    """MuJoCo hat die Rechnung wegen ungültiger Werte zurückgesetzt. Der Arm stünde dann falsch."""


class MujocoArm(FakeArm):
    def __init__(self, config, urdf_xml, sim, start=None, werte=None, netze=True):
        super().__init__(config, urdf_xml, sim, start)
        self.model = self._modell(urdf_xml, config, sim, werte, netze)
        self.data = mujoco.MjData(self.model)
        ids = [self.model.joint(j.name).id for j in self.joints]
        self._qadr = np.array([self.model.jnt_qposadr[i] for i in ids])
        self._dadr = np.array([self.model.jnt_dofadr[i] for i in ids])
        self._zeitschritt = float(self.model.opt.timestep)
        self._nutzlast = self.model.body(modell.NUTZLAST).id
        self._kugel = self.model.geom(modell.NUTZLAST_KUGEL).id
        self._nutzlast_gesetzt = 0.0
        self._in_mujoco()
        mujoco.mj_forward(self.model, self.data)

    # Drei Stellen für greifer.MujocoWelt, das mehr in dasselbe Modell nimmt.

    def _modell(self, urdf_xml, config, sim, werte, netze):
        return modell.baue_modell(urdf_xml, config, sim, werte, netze)

    def _vor_schritt(self, h):
        """Vor jedem mj_step von h Sekunden, die Gelenkmomente stehen schon."""

    def _nach_schritt(self, h):
        """Nach jedem mj_step."""

    def _in_mujoco(self):
        """q und qd sind der Zustand, wie bei FakeArm. Von außen gesetzte Werte gelten so auch hier."""
        self.data.qpos[self._qadr] = self.q
        self.data.qvel[self._dadr] = self.qd

    def aktualisieren(self):
        """Rechnet Lagen, Kontakte und Kräfte für q, qd und Nutzlast, ohne die Zeit weiterzuschalten."""
        self._nutzlast_setzen()
        self._in_mujoco()
        mujoco.mj_forward(self.model, self.data)

    def haltemomente(self):
        """Gelenkmomente, die Schwerkraft und Nutzlast in der Stellung q fordern (qfrc_bias bei qd = 0), Nm."""
        qd = self.qd.copy()
        self.qd[:] = 0.0
        self.aktualisieren()
        out = np.array(self.data.qfrc_bias[self._dadr])
        self.qd[:] = qd
        self.aktualisieren()
        return out

    def _nutzlast_setzen(self):
        if self.payload == self._nutzlast_gesetzt:
            return
        self.model.body_mass[self._nutzlast] = self.payload
        # MuJoCo rechnet body_subtreemass nur beim Übersetzen, also hier nachziehen
        masse = np.array(self.model.body_mass)
        for k in range(self.model.nbody - 1, 0, -1):
            masse[self.model.body_parentid[k]] += masse[k]
        self.model.body_subtreemass[:] = masse
        # Nur fürs Auge: die Kugel am Greifpunkt erscheint mit der Nutzlast und wächst mit ihr
        self.model.geom_rgba[self._kugel, 3] = 0.85 if self.payload > 0 else 0.0
        self.model.geom_size[self._kugel, 0] = 0.02 + 0.012 * self.payload ** (1.0 / 3.0)
        self._nutzlast_gesetzt = self.payload

    def step(self, dt):
        """Rechnet dt Sekunden. Ist dt größer als der Zeitschritt, in gleichen Teilschritten.

        Jeder Teilschritt geht wie FakeArm.step: Zeit und Überwachung, Moment aus dem Motor,
        Bewegung (hier MuJoCo, Anschläge eingeschlossen), Motorwinkel aus q. Gibt die Rahmen
        zurück, die die Motoren von sich aus senden, nur bei verbundenem Bus.
        """
        teile = max(1, int(round(dt / self._zeitschritt)))
        h = dt / teile
        self.model.opt.timestep = h
        out = []
        for _ in range(teile):
            self.time += h
            for motor in self.motors:
                out += motor.tick(self.time)
            self._nutzlast_setzen()
            self._in_mujoco()
            for k, (joint, motor) in enumerate(zip(self.joints, self.motors)):
                motor.torque = motor.drive_torque()
                self.data.qfrc_applied[self._dadr[k]] = joint.joint_effort(motor.torque)
            self._vor_schritt(h)
            mujoco.mj_step(self.model, self.data)
            if self.data.warning[mujoco.mjtWarning.mjWARN_BADQACC].number:
                raise MujocoInstabil(f'MuJoCo instabil bei t = {self.time:.3f} s')
            self.q[:] = self.data.qpos[self._qadr]
            self.qd[:] = self.data.qvel[self._dadr]
            self._sync_motors()
            self._nach_schritt(h)
        self.model.opt.timestep = self._zeitschritt
        return out if self.bus_connected else []
