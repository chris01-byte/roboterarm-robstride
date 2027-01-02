"""Wie genau wiegt der Arm beim Anheben? Am Armmodell mit Schwerkraft, Reibung und den echten Reglern. Ohne ROS."""
import copy
import math
from pathlib import Path

import numpy as np
import pytest
import xacro
import yaml

from roboterarm_kalibrierung.modell import Arm
from roboterarm_planning.gewicht import Stand, Waage
from roboterarm_robstride import joints
from roboterarm_robstride import protocol as p
from roboterarm_sim.arm import FakeArm

SRC = Path(__file__).resolve().parents[2]
URDF = xacro.process_file(str(SRC / 'roboterarm_description' / 'urdf' / 'roboterarm.urdf.xacro')).toxml()
SIM = yaml.safe_load((SRC / 'roboterarm_sim' / 'config' / 'sim.yaml').read_text(encoding='utf-8'))
CFG = joints.load()
WAAGE = Waage(Arm(URDF), [j.limit_torque * j.gear_ratio for j in CFG.joints])
# Aus der Griffserie: Vorgriff, Griff und 30 mm darüber, Grad
VORN = ((-110.1, 23.5, 80.3, 113.5, 115.8, -25.3), (-70.7, 30.6, 47.8, 89.1, 113.5, -19.2), (-67.3, 32.3, 41.0, 95.8, 113.6, -29.1))
MITTE = ((-5.3, 17.1, -0.2, 102.7, 89.9, -29.8), (-5.5, 35.6, -0.1, 68.4, 89.9, -14.0), (-5.5, 37.6, -0.1, 75.4, 89.9, -23.0))
HINTEN = ((-4.8, 29.6, -0.1, 80.4, 89.9, -20.0), (-4.8, 54.6, -0.2, 25.4, 89.8, 10.0), (-4.8, 53.8, -0.2, 38.0, 89.9, -1.8))


class Griff:
    def __init__(self, reibung):
        sim = copy.deepcopy(SIM)
        for motor in sim['motors'].values():
            motor['coulomb'] *= reibung
        sim['gearbox_coulomb'] *= reibung
        self.sim = sim

    def soll(self, winkel, sekunden):
        for _ in range(int(round(sekunden * 100))):
            for j, q in zip(CFG.joints, winkel):
                self.arm.handle(p.make_motion(j.can_id, j.profile, j.motor_position(q), 0, 0, j.kp, j.kd))
            for _ in range(10):
                self.arm.step(0.001)
            self.gemessen.append((self.arm.q.copy(),
                                  [j.joint_effort(m.torque) for j, m in zip(CFG.joints, self.arm.motors)]))

    def fahren(self, von, nach, sekunden=1.2):
        for x in np.linspace(0.0, 1.0, int(sekunden * 100)):
            self.soll(np.radians(von) + (np.radians(nach) - np.radians(von)) * x * x * (3 - 2 * x), 0.01)

    def stand(self):
        self.gemessen = []
        self.soll(self.steht, 0.2)
        return Stand(*(tuple(np.mean([g[k] for g in self.gemessen], axis=0)) for k in (0, 1)))

    def wiegen(self, lagen, kg):
        vor, griff, oben = lagen
        self.gemessen, self.arm = [], FakeArm(CFG, URDF, self.sim, list(np.radians(vor)))
        for j in CFG.joints:
            self.arm.handle(p.make_write_param(j.can_id, CFG.host_id, p.PARAM_LIMIT_TORQUE, j.limit_torque))
            self.arm.handle(p.make_enable(j.can_id, CFG.host_id))
        self.fahren(vor, griff)
        self.steht = np.radians(griff)
        self.soll(self.steht, 0.4)
        leer = self.stand()
        self.arm.payload = kg
        self.fahren(griff, oben)
        self.steht = np.radians(oben)
        self.soll(self.steht, 0.5)
        return WAAGE.wiegen(leer, self.stand())


@pytest.mark.parametrize('lagen, kg, reibung', [(VORN, 0.85, 1.0), (MITTE, 0.0, 1.0), (MITTE, 0.85, 3.0), (HINTEN, 0.85, 1.0),
                                                (MITTE, 1.1, 3.0)],
                         ids=['vorn', 'leer', 'dreifache Reibung', 'hinten', 'zu schwer, dreifache Reibung'])
def test_it_weighs_to_100_grams(lagen, kg, reibung):
    g = Griff(reibung).wiegen(lagen, kg)
    assert abs(g.kg - kg) < 0.10, f'{g.kg:.3f} kg statt {kg}'
    assert g.zu_schwer is g.mindestens is (kg > 1.0)        # ab 1 kg kann es durch die Backen rutschen


@pytest.mark.parametrize('lagen, kg, reibung', [(VORN, 1.7, 1.0), (HINTEN, 1.1, 3.0)])
def test_what_the_arm_cannot_hold_counts_as_too_heavy(lagen, kg, reibung):
    """Steht J4 an seiner Momentgrenze, wiegt es mindestens so viel. Ausgestreckt ist das mit den Massen aus dem CAD und
    dreifacher Reibung schon bei 1,1 kg so."""
    g = Griff(reibung).wiegen(lagen, kg)
    assert g.mindestens and g.zu_schwer and math.isfinite(g.kg)
