"""Grasp poses for objects standing on a table. No ROS dependency.

Side grasp: the gripper comes in horizontally or slightly from above, the
jaws close horizontally and the camera sits on top. The pose is that of the
frame arm_grasp_point: z = approach direction, y = jaw axis, x = camera side.
"""
import math
from dataclasses import dataclass

import numpy as np

YAW_STEPS_DEG = (0, 15, -15, 30, -30, 45, -45)
PITCH_STEPS_DEG = (0, 20, 40)
BOX_TURN_MAX_DEG = 60   # so weit darf der Greifer an einer Schachtel seitlich stehen
# Eine Schachtel von 40 x 60 mm hält in jeder Drehung zwischen den Backen, gerechnet in MuJoCo mit 20 N und Reibwerten von
# 0,4 bis 1,0. Steht sie wenig schräg, dreht sie sich beim Schließen gerade. Steht sie sehr schräg, sitzt sie fest über Eck.
# Dazwischen verkantet sie und rutscht bis 2,2 mm. Deshalb ist jede Richtung erlaubt, und die flachste geht vor.
# So gibt es an jedem Platz der Griffserie waagrechte Griffe.
BOX_SKEW_STEP_DEG = 5
GANZ_OFFEN = 0.085      # m zwischen den Backen, weiter geht der Greifer nicht auf
GREIFBAR = 0.081        # m: Breiter darf nicht sein, was dazwischen soll. So bleiben auf jeder Seite 2 mm, genauer kennt der Arm die Mitte nicht
PRE_GRASP = 0.10        # Abstand vor dem Griff, entlang der Anfahrrichtung
# Näher als NAH an der Schulter fehlt dafür manchmal der Platz: Der Ellbogen müsste sich weiter beugen, als er kann. An
# Tischen ab 0,78 m gab es dadurch 7 bis 11 cm hinter der Kante Stellen ohne Griff (25.12.2026). Dort reicht ein kürzerer
# Weg, bei dem die offenen Finger noch 1 cm vor einer 65 mm dicken Dose stehen.
PRE_GRASP_NAH = 0.08
NAH = 0.45
LIFT = 0.05             # Anheben nach dem Greifen
GRIP_HEIGHT = 0.06      # so hoch über dem Tisch steht die Mitte der Backen, wenn der Gegenstand hoch genug ist
GRIP_BELOW_TOP = 0.025  # so weit unter der Oberkante bleibt sie: halbe Backenhöhe 8,5 mm und Reserve


@dataclass(frozen=True)
class Grasp:
    yaw_deg: float
    pitch_deg: float
    position: tuple         # grasp point
    rotation: np.ndarray    # columns x, y, z of arm_grasp_point
    pre: tuple              # pre-grasp position
    lift: tuple             # position after lifting
    width: float = None     # room a box needs between the jaws, m; None: as measured, for round objects
    side: float = None      # side of the box the jaws close over, m
    hold: tuple = None      # where the arm lifts it from there, to stand still while the robot drives back; None: nowhere

    @property
    def quaternion(self):
        """x, y, z, w"""
        return quat_from_matrix(self.rotation)


def grip_height(height):
    """Height of the grip point above the table for an object of this height, m.

    High, because the forearm hangs only just above the table: At half the height of the cup it was 3 mm away at some
    places, and the arm sags by 5 mm.
    """
    return max(0.03, min(GRIP_HEIGHT, height - GRIP_BELOW_TOP))


def grasp_rotation(yaw, pitch):
    z = np.array([math.cos(pitch) * math.cos(yaw), math.cos(pitch) * math.sin(yaw), -math.sin(pitch)])
    y = np.array([math.sin(yaw), -math.cos(yaw), 0.0])
    x = np.cross(y, z)
    return np.column_stack([x, y, z])


def candidates(center, grip_height, lift=LIFT):
    """Grasp poses for an object whose axis stands at center (x, y), grip point height grip_height.

    The base direction points from the shoulder to the object. Around it the
    gripper may turn sideways and tilt down; the order is the preference.
    """
    return _grasps(center, grip_height, [(dyaw, None, None) for dyaw in YAW_STEPS_DEG], lift)


def box_candidates(center, grip_height, yaw, width, length, lift=LIFT):
    """Grasp poses for a box that stands turned. yaw: direction of its long side, width and length: its sides, m.

    Best are the four directions in which the pads lie flat on a side: along the long side the jaws close over the
    width, along the short side over the length (Grasp.side). The arm reaches only part of them, so the gripper may
    stand askew, the flattest poses first, up to 45 degrees, where the pads hold two opposite edges. Tilted poses come
    last, because the box then hangs tilted in „Tragen am Tisch“. Grasp.width is the room the box needs between the
    jaws. If it turns itself flat while they close, it ends up as wide as side. Poses with more room than the jaws open are left out.
    """
    base = math.atan2(center[1], center[0])
    turns = []
    for skew in range(0, 46, BOX_SKEW_STEP_DEG):
        here = []
        for k in range(4):
            side, depth = (width, length) if k % 2 == 0 else (length, width)
            room = side * math.cos(math.radians(skew)) + depth * math.sin(math.radians(skew))
            if room > GREIFBAR:
                continue
            flat = math.degrees(math.remainder(yaw + k * math.pi / 2 - base, math.tau))
            # 45 Grad von dieser Seite sind auch 45 Grad von der nächsten, deshalb dort nur eine Richtung
            here += [(flat + s, room, side) for s in sorted({skew, -skew} - {-45}) if abs(flat + s) <= BOX_TURN_MAX_DEG]
        turns += sorted(here, key=lambda turn: abs(turn[0]))
    return _grasps(center, grip_height, turns, lift)


def _grasps(center, grip_height, turns, lift):
    """Grasps for every pitch and every turn (degrees from the base direction, width, side)."""
    base = math.atan2(center[1], center[0])
    out = []
    ways = (PRE_GRASP, PRE_GRASP_NAH) if math.hypot(center[0], center[1]) < NAH else (PRE_GRASP,)
    for pitch in PITCH_STEPS_DEG:       # erst waagrecht, mit beiden Wegen: Geneigt gegriffen hängt der Gegenstand schief
        for before in ways:
            for dyaw, width, side in turns:
                yaw, tilt = base + math.radians(dyaw), math.radians(pitch)
                rot = grasp_rotation(yaw, tilt)
                pos = np.array([center[0], center[1], grip_height])
                approach = rot[:, 2]
                out.append(Grasp(dyaw, pitch, tuple(pos), rot, tuple(pos - before * approach),
                                 tuple(pos + np.array([0.0, 0.0, lift])), width, side))
    return out


def quat_from_matrix(r):
    """Quaternion x, y, z, w of a rotation matrix."""
    t = np.trace(r)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        w, x, y, z = 0.25 * s, (r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s, (r[1, 0] - r[0, 1]) / s
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2]) * 2
        w, x, y, z = (r[2, 1] - r[1, 2]) / s, 0.25 * s, (r[0, 1] + r[1, 0]) / s, (r[0, 2] + r[2, 0]) / s
    elif r[1, 1] > r[2, 2]:
        s = math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2]) * 2
        w, x, y, z = (r[0, 2] - r[2, 0]) / s, (r[0, 1] + r[1, 0]) / s, 0.25 * s, (r[1, 2] + r[2, 1]) / s
    else:
        s = math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1]) * 2
        w, x, y, z = (r[1, 0] - r[0, 1]) / s, (r[0, 2] + r[2, 0]) / s, (r[1, 2] + r[2, 1]) / s, 0.25 * s
    q = np.array([x, y, z, w])
    return q / np.linalg.norm(q)
