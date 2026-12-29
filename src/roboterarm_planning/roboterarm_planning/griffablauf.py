"""Plan, and on request drive, the grasp of an object standing on the table. Needs ROS.

Steps: Vorgriff (PTP, else OMPL), Anfahrt (LIN), Greifen, Anheben (LIN).
Every step is planned first, then checked by the caller's check function, and
only then driven, exactly as planned. Without a drive function nothing moves.
"""
import math

import numpy as np

from . import griff

# starting points for the inverse kinematics: elbow below, elbow above, arm stretched forward
SEEDS = (
    [math.radians(v) for v in (0, 35, 0, 90, 90, -20)],
    [math.radians(v) for v in (0, 80, 0, -70, 90, 0)],
    [math.radians(v) for v in (0, 60, 0, 0, 90, 0)],
)
MAX_JUMP = math.radians(60)     # Vorgriff und Griff müssen auf demselben Lösungszweig liegen
RUHE = [0.0] * 6                                                                    # Haltungen aus contracts/gelenke.md
TRAGEN = [math.radians(v) for v in (0, 0, 0, 90, 90, 0)]
TRAGEN_AM_TISCH = [math.radians(v) for v in (-55, 88, 134, 107, 161, 41)]
AM_TISCH_BIS = -0.26            # m: „Tragen am Tisch“ gilt, solange die Fläche mindestens so weit unter der Schulter liegt
HOCH_HALTEN = 0.08              # m: Über höheren Flächen hebt der Arm nur so hoch und hält still, bis der Roboter zurück ist
# Am Vorgriff wird gegen den Durchhang nachgestellt, in der Simulation um bis zu 0,6°. Liegt dort ein
# Gelenk auf seiner Grenze, lehnt MoveIt das Nachstellen ab und der Greifpunkt bleibt daneben (A3).
# 1° deckt den gemessenen Durchhang. 2° kosteten die vorderste Reihe der Griffkarte, dort steht J3
# im Vorgriff bei 148° bis 149°.
LIMIT_MARGIN = math.radians(1.0)


class Outcome:
    def __init__(self):
        self.ok = False
        self.reason = 'keine Lösung für den Griff'
        self.grasp = None
        self.steps = []         # (name, Result)
        self.tries = {}         # how often each reason came up

    @property
    def end(self):
        return self.steps[-1][1].end if self.steps else None


def traegt_am_tisch(scene):
    """True, wenn der Arm den Gegenstand nach dem Anheben in „Tragen am Tisch“ nimmt.

    Über einer Küchenzeile läge der Greifer dort in der Platte. Dann hebt er ihn um HOCH_HALTEN und hält still, der
    Roboter fährt gerade zurück, und erst frei vor der Fläche geht der Arm nach „Tragen“.
    """
    return scene.table_top_z <= AM_TISCH_BIS + 1e-6


def clear_of_limits(q, limits, margin=LIMIT_MARGIN):
    """True if every angle of q lies at least margin inside its limits (lower, upper)."""
    lower, upper = limits
    q = np.asarray(q, float)
    return bool(np.all(q >= np.asarray(lower) + margin) and np.all(q <= np.asarray(upper) - margin))


def plan_grasp(planer, name, center, grip_height, start, check=None, drive=None, body=None, lift=griff.LIFT,
               grasps=None):
    """Find and plan a grasp of object name standing at center.

    lift: how far the object is lifted after closing, m.
    body: the object as a collision body. With it, the object is hung onto the gripper
    where it will be after the approach, not where the arm happens to stand.
    grasps: the poses to try, in this order, for example griff.box_candidates(). None: those for round objects.
    A pose may come as (Grasp, joint angles in the grasp), if the arm has to reach it just so (umsehen.Fund.wahl).
    check(step_name, result) -> True if the planned path is acceptable.
    drive(step_name, result) -> True after the path was driven. Without drive
    the scene is restored afterwards; with drive the object stays on the gripper.
    """
    out = Outcome()
    check = check or (lambda step, result: True)
    tried = set()
    for g in griff.candidates(center, grip_height, lift) if grasps is None else grasps:
        g, seeds = (g[0], [list(g[1])]) if isinstance(g, tuple) else (g, SEEDS)
        for seed in seeds:
            q_grasp = planer.ik_solution(g.position, g.quaternion, seed=seed, avoid_collisions=False)
            if q_grasp is None:
                out.tries['keine Lösung für den Griff'] = out.tries.get('keine Lösung für den Griff', 0) + 1
                continue
            key = (g.yaw_deg, g.pitch_deg, g.pre, tuple(np.round(np.degrees(q_grasp))))
            if key in tried:
                continue
            tried.add(key)
            q_pre = planer.ik_solution(g.pre, g.quaternion, seed=q_grasp)
            if q_pre is None or np.abs(np.array(q_pre) - q_grasp).max() > MAX_JUMP:
                out.reason = 'kein freier Vorgriff'
                out.tries[out.reason] = out.tries.get(out.reason, 0) + 1
                continue
            if not clear_of_limits(q_pre, planer.limits):
                out.reason = 'Vorgriff zu nah an einer Gelenkgrenze'
                out.tries[out.reason] = out.tries.get(out.reason, 0) + 1
                continue
            to_pre, _ = planer.joints(q_pre, start=start)
            if not to_pre.ok or not check('Vorgriff', to_pre):
                out.reason = 'kein Weg zum Vorgriff'
                out.tries[out.reason] = out.tries.get(out.reason, 0) + 1
                continue
            planer.allow(name, 'arm_link6', True)
            approach = planer.pose(g.position, g.quaternion, start=to_pre.end, linear=True)
            if not approach.ok or not check('Anfahrt', approach):
                planer.allow(name, 'arm_link6', False)
                out.reason = 'Anfahrt nicht gerade möglich'
                out.tries[out.reason] = out.tries.get(out.reason, 0) + 1
                continue
            planer.attach(name, body=body, at=approach.end)
            lift, hold = planer.pose(g.lift, g.quaternion, start=approach.end, linear=True), None
            if lift.ok and g.hold is not None:
                hold = planer.pose(g.hold, g.quaternion, start=lift.end, linear=True)
            planer.detach(name)
            if body is not None:                        # put it back where it stands
                planer.remove([name])
                planer.add([body])
            if not lift.ok or not check('Anheben', lift) or hold is not None and not (hold.ok and check('Halten', hold)):
                planer.allow(name, 'arm_link6', False)
                out.reason = 'Anheben nicht möglich'
                out.tries[out.reason] = out.tries.get(out.reason, 0) + 1
                continue
            out.ok, out.reason, out.grasp = True, '', g
            out.steps = [('Vorgriff', to_pre), ('Anfahrt', approach), ('Anheben', lift)] + ([('Halten', hold)] if hold else [])
            if drive is None:
                planer.allow(name, 'arm_link6', False)
                return out
            planer.allow(name, 'arm_link6', False)
            for step, result in out.steps:
                if step == 'Anfahrt':
                    planer.allow(name, 'arm_link6', True)
                if step == 'Anheben':
                    planer.attach(name)
                if not drive(step, result):
                    out.ok, out.reason = False, f'{step} nicht gefahren'
                    return out
            return out
    return out


def plan_put_down(planer, name, g, above, standing, held, gripped_at):
    """Plan to set down what hangs on the gripper and to take the hand away: ((Absetzen, Zurückziehen), '') or (None, why not).

    g: Grasp with the place: position is the grasp point once the object stands, pre where the open hand goes back to. above: joint
    angles over the place. standing: the object as a body, standing there. held: the body as it stood when it was gripped, at the
    joint angles gripped_at. Nothing moves, and the object hangs on the gripper again afterwards.
    """
    planer.allow(name, 'tisch', True)                           # the surface may be some mm lower than the robot has measured
    down = planer.pose(g.position, g.quaternion, start=list(above), linear=True)
    if not down.ok:
        planer.allow(name, 'tisch', False)
        return None, f'nicht gerade hinunter: {down}'
    planer.remove([name])
    planer.add([standing])
    planer.allow(name, 'arm_link6', True)
    back = planer.pose(g.pre, g.quaternion, start=down.end, linear=True)
    planer.allow(name, 'arm_link6', False)
    planer.attach(name, body=held, at=list(gripped_at))
    if not back.ok:
        planer.allow(name, 'tisch', False)
        return None, f'die Hand kommt nicht gerade zurück: {back}'
    return (down, back), ''
