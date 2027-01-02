"""Hinsehen, nachmessen, annähern (Meilenstein C4). Needs ROS.

From a reported spot (by hand or from the OAK, to about 5 cm): look around until
the way to a grasp is known (umsehen.py), measuring the object on the way.
Behind the edge of the surface the arm only goes where the camera saw free space.
Every path is planned, checked and then driven exactly. Nothing moves unless
hardware and trajectory controller were released by a person before.
"""
import time
from dataclasses import replace

import numpy as np
import rclpy
from rclpy.time import Time
from sensor_msgs.msg import Image, JointState

from roboterarm_planning import aufrecht, erreichbar, flaeche, gewicht, griff, griffablauf, karte, szene
from roboterarm_planning.planer import SAME_POINT, planned
from roboterarm_planning.pruefung import along, check_path, clearances, nearest

from . import blick, messen, platz, umsehen

JOINTS = blick.JOINTS
FIRST_LOOK, SECOND_LOOK, unknown_volume = blick.FIRST_LOOK, blick.SECOND_LOOK, blick.unknown_volume
body_of = blick.body_of
# So viel Luft lassen freie Fahrten zu Tisch, Körper und Gegenständen. Der Arm hängt am Greifpunkt bis 5,5 mm durch. Ohne
# Abstand streifte er in MuJoCo auf 2 von 34 freien Fahrten die Tischplatte, mit 15 und 35 N (24.12.2026).
ABSTAND = 0.010
UMGEBUNG = *flaeche.GEMESSEN, karte.Karte.name          # Diese Körper ändern sich, wenn der Roboter fährt.
MIT_LUFT, OHNE_LUFT = 3, 12  # so oft wird geplant: erst mit um ABSTAND dickerem Tisch und Gegenstand, dann ohne
# Nach dem Zurückfahren, siehe tragen(). rad, m: So weit dürfen Drehung und Höhe der Fläche anders sein als vorher. Und m:
# So weit vor der Kante beginnt der Arm eine freie Fahrt, 1 cm mehr als MoveIts Hülle an den Fingern zu groß ist.
GERADE, DAVOR = (np.radians(3.0), 0.02), 0.022
BLICK = 2, 1                 # beim Umsehen seltener: Geht es zu einem Blick nicht, gibt es noch andere
LAENGSTENS = 60.0            # s: So lange dauert keine Fahrt. Käme mehr heraus, stimmte der Zeitplan nicht
GRIFF = 3, 3                 # zu einem Griff auch: Ist es dort zu eng, nimmt er einen anderen oder sieht noch einmal hin


def depth_of(msg):
    if msg.encoding != '16UC1':
        raise ValueError(f'Tiefenbild im Format {msg.encoding} wird nicht unterstützt')
    raw = np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.step // 2)[:, :msg.width]
    return raw.astype(float) / 1000.0


class Steckengeblieben(RuntimeError):
    """A checked path was not driven to its end, for example because a motor stopped."""


class Looker:
    def __init__(self, node, planer, world, depth_topic='gemini/depth/image_raw'):
        self.node = node
        self.planer = planer
        self.world = world
        self.depth = None
        self.joints = None
        self.moveit_map = None                          # what MoveIt got instead of the map in the scene
        self.momente = None                             # [(Winkel, Momente)] je Meldung, solange stand() misst
        self.umsicht = None                             # der Vorrat an Blicken, erst geladen, wenn er gebraucht wird
        self.last = None                                # the last path driven to its end
        self.kette = []                                 # the way from where umsehen() began to the object, path by path, see zurueck()
        self.seen = None                                # (map, the same one with only what the camera saw), see air()
        self.huelle = None                              # points on the arm for aufrecht(), made once
        node.create_subscription(Image, depth_topic, lambda m: setattr(self, 'depth', m), 2)
        node.create_subscription(JointState, 'joint_states', self._on_joints, 20)
        self.suche = None                       # the last platz.Suche, see heim()
        self._scene_changed()

    def _scene_changed(self):
        self.skip = {('arm_base_link', b.name) for b in self.world.scene.obstacles}
        self.tables = [b for b in self.world.scene.obstacles if b.name in UMGEBUNG]

    def use(self, scene, moveit_map=None):
        """Plan and check with this scene from now on, for example with the measured surface (Flaeche.in_szene).

        moveit_map: MoveIt gets this map instead of the one in the scene, see umsehen.Wege.fuer_moveit.
        """
        vorher = {b.name for b in self.tables}
        self.world.scene, self.moveit_map = scene, moveit_map
        self._scene_changed()
        self.planer.add([moveit_map if moveit_map is not None and b.name == karte.Karte.name else b
                         for b in self.tables])         # MoveIt replaces the body of that name
        weg = sorted(vorher - {b.name for b in self.tables})
        if weg:
            self.planer.remove(weg)

    def umsehen(self, hint, kind, lift=None, hint_error=None, pitch=None, patient=True):
        """Look around until a grasp of the object at hint (x, y) is planned over ground the camera has seen: umsehen.Fund.

        lift: how far the arm lifts the object at first, for example to weigh it, m. None: as far as it holds it afterwards.
        hint_error: how far off hint can be at most, m, if that is known, see messen.measure. pitch: see umsehen.griffe.
        patient: False if the robot can still drive up again from further away. Where only its view to the rear is missing, the arm
        then says so at once (umsehen.NOCH).
        The planned steps are in found.plan (griffablauf.Outcome), from the way to the pre-grasp on, for run(). Nothing of them is
        driven yet. The scene then holds the map of what the camera saw. The object itself is not part of it but stands
        there as body ziel. Without a grasp found.grund says why, and found.meldung what to tell the person.

        The map holds as long as the robot stands still and nobody moves anything. For another grasp after a drive it starts
        anew: call use() and umsehen() again. Only tragen() takes it along, when the robot has driven straight back.
        """
        self._umsicht_bereit()
        scene, self.kette = self.ohne_karte(), []

        def drive(q, mapped):
            self.use(mapped)
            done = self.drive(q, tries=BLICK)[0]
            if done:
                self.kette.append(self.last)
            return done

        def plan(found):
            self.use(replace(scene, obstacles=scene.obstacles + (found.karte,)), found.fuer_moveit)
            self.planer.add([found.ziel])
            grasps = [(g if lift is None else replace(g, lift=(*g.position[:2], g.position[2] + lift), hold=g.lift),
                       joints[erreichbar.HERAN]) for g, joints in found.wahl]
            center, start, free = found.messung.center[:2], self.planer.start(self.joints), []

            def check(step, result):
                """Also: Is there a way to the pre-grasp that keeps margin? Better to know before the arm has chosen."""
                if not self.enough_room(step, result):
                    return False
                if step == 'Vorgriff':
                    free[:] = self.plan(result.end, start, extra=[found.ziel], tries=GRIFF)
                    return free[0].ok and free[1] is None
                return True
            out = griffablauf.plan_grasp(self.planer, 'ziel', center, found.wahl[0][0].position[2], start,
                                         body=found.ziel, grasps=grasps, check=check)
            if not out.ok:
                self.planer.remove(['ziel'])
                return None
            out.steps[0] = 'Vorgriff', free[0]
            found.halten = out.grasp.hold or out.grasp.lift
            return out
        found = umsehen.erkunden(self.umsicht, scene, hint, kind, drive, self.pictures, plan, hint_error, pitch, patient)
        if found.plan:
            self.kette += [path for step, path in found.plan.steps if step in ('Vorgriff', 'Anfahrt')]
        self.use(replace(scene, obstacles=scene.obstacles + (found.karte,)), found.fuer_moveit)
        return found

    def _umsicht_bereit(self):
        if self.umsicht is None or not self.umsicht.passt(self.world.scene):
            self.umsicht = umsehen.Umsicht(self.world)

    def nachstellen(self, q, measured=None):
        """Let the arm, which hangs a little below its set point, really stand in q, the end of its last path: (done, text).

        measured: the angles it hangs at, averaged over a while. None: the last ones it reported.
        """
        measured = self.joints if measured is None else measured
        reason = self.planer.trim(q, measured)
        return not reason, reason or f'um {np.degrees(np.abs(np.subtract(q, measured)).max()):.1f}°'

    def aufrecht(self, q, ding, attached, margin=ABSTAND, seen_only=False, tries=3):
        """Take the held object to joint angles q and keep it upright all the way (aufrecht.py): (done, text).

        ding: aufrecht.Ding, attached: its surface as in check_path. margin and seen_only: as in plan(). The path is found without
        MoveIt, so MoveIt has to agree to every pose of it, besides our own check. With a map only the real arm has to stay out of
        what nobody saw. MoveIt's bodies are up to 3 cm larger, for it that is free (umsehen.Umsicht.fuer_moveit).
        """
        start, scene, haut = np.asarray(self.planer.start(self.joints), float), self.world.scene, attached[0][2]
        if not np.all(np.isfinite(start)):
            return False, 'der Arm meldet keine Winkel'
        self.huelle = self.huelle or aufrecht.Huelle(self.world.geometry)
        mapped = next((b for b in scene.obstacles if b.name == karte.Karte.name), None)
        raum = aufrecht.Raum(self.world, scene, ding, haut, self.huelle, max(aufrecht.LUFT, margin + 0.002))
        suche, grund = aufrecht.Wegsuche(raum), 'kein Weg, auf dem der Gegenstand senkrecht bleibt'
        for _ in range(tries):
            weg = suche.suchen(start, q)
            if weg is None:
                break
            if mapped is not None:
                self._umsicht_bereit()
                self.use(scene, self.umsicht.fuer_moveit(mapped, ((weg, haut),)))
            result, grund = self.check(weg, attached, margin, seen_only)
            if result is not None:
                return self.run(result, attached=attached)
        return False, grund

    def check(self, weg, attached=(), margin=ABSTAND, seen_only=False, extra=()):
        """Is a path found without MoveIt, (n, 6), good enough to drive? (Result, '') for run(), or (None, why not)."""
        result = planned(weg)
        if not result.duration < LAENGSTENS:
            return None, f'der Zeitplan kommt auf {result.duration:.0f} s'
        near = self.near(result, extra, attached=attached, margin=margin)
        if near is not None and not (seen_only and result.clear and all(result.clear)):
            return None, f'{near[0]} käme bis auf {near[2] * 1000:.0f} mm an {near[1]}'
        text = self.planer.in_the_way(weg)
        return (None, text) if text else (result, '')

    def platz_suchen(self, ding, attached, wunsch=None, umkreis=platz.UMKREIS, margin=ABSTAND, plan=lambda found: True):
        """Look around with the held object in hand until a place to put it down is known: platz.Platz.

        The scene is the one with the surface measured now. wunsch: (x, y) where it shall stand, umkreis: how far beside that will do,
        m. Every look is taken with the object upright, and the arm goes only where the camera saw free space. Afterwards the scene
        holds the map of what it saw. Platz.stelle says where, Platz.bahn is the checked path over the place, for run(). plan(found):
        plans the rest before anything moves over the surface. If it returns False, the arm goes on looking.
        """
        self._umsicht_bereit()
        scene, self.kette = self.ohne_karte(), []
        self.huelle = self.huelle or aufrecht.Huelle(self.world.geometry)
        # What was seen from here before still holds, if the robot has not moved: The arm may stand over the surface.
        alt = next((b for b in self.tables if b.name == karte.Karte.name), None)
        self.suche = suche = platz.Suche(self.umsicht, scene, ding, attached[0][2], self.planer.start(self.joints), self.huelle, alt,
                                         atem=self.planer.check_abbruch)
        log = self.node.get_logger()

        def drive(weg, mapped):
            self.use(mapped, self.umsicht.fuer_moveit(mapped.obstacles[-1], ((weg, attached[0][2]),)))
            result, text = self.check(weg, attached, margin, seen_only=True)
            if result is not None:
                done, text = self.run(result, attached=attached)
                if not done:                            # nobody knows now where on this path the arm stands
                    raise Steckengeblieben(text)
            log.info(f'Blick: {text}')
            return result is not None

        def good(found):
            self.use(replace(scene, obstacles=scene.obstacles + (found.karte,)), found.fuer_moveit)
            found.bahn, text = self.check(found.weg, attached, margin, seen_only=True)
            if text:
                log.info(f'Weg über den Platz abgelehnt: {text}')
            return found.bahn is not None and plan(found)
        return suche.suchen(drive, self.pictures, wunsch, umkreis, good, log.info)

    def heim(self, attached=(), margin=ABSTAND, steht=None):
        """Back to where platz_suchen() began, through what it saw there: (done, text). The robot must not have moved since.

        steht: the body the arm has just put down, the hand is empty then. In narrow surroundings MoveIt often finds no way out.
        """
        if self.suche is None:
            return False, 'er hat sich hier nicht umgesehen'
        weg, extra = self.suche.heimweg(self.planer.start(self.joints), steht), () if steht is None else (steht,)
        if weg is None:
            return False, 'kein Weg zurück durch gesehenen Raum'
        ding = np.zeros((1, 3)) if steht is not None else attached[0][2]
        self.use(self.suche.mit_karte, self.umsicht.fuer_moveit(self.suche.karte, ((weg, ding),)))
        result, text = self.check(weg, attached, margin, seen_only=True, extra=extra)
        return (False, text) if result is None else self.run(result, extra, attached=attached)

    def eng_hier(self, attached=(), margin=ABSTAND):
        """(link, body, distance in m) if the arm stands nearer than margin to something measured, else None. The map does not count."""
        near = clearances(self.world.geometry, self.ohne_karte(), JOINTS, self.planer.start(self.joints), margin, skip=self.skip,
                          attached=attached)
        return min(((*wer, d) for wer, d in near.items()), key=lambda n: n[2], default=None)

    def tragen_am_tisch(self, attached, margin=ABSTAND, ding=None):
        """Take the held object to „Tragen am Tisch“ if there is room and the robot can drive back from there: (done, text).

        attached: the object as in check_path, ding: the same as aufrecht.Ding, it then stays upright on the way and there. If
        not done, the arm still stands where it lifted the object. That will do as well, umsehen() only offers grasps from where
        the robot can drive back.
        """
        if not griffablauf.traegt_am_tisch(self.world.scene):
            return False, 'die Fläche ist zu hoch dafür'
        q = griffablauf.TRAGEN_AM_TISCH
        if ding is not None:
            q = aufrecht.mit_hand(self.world.arm, q[:4], ding.neigung, q[4])[0]
        mapped = next((b for b in self.tables if b.name == karte.Karte.name), None)
        if mapped is not None and not self.umsicht.kommt_zurueck(mapped, q, attached[0][2]):
            return False, 'dort steht etwas, oder niemand hat hingesehen'
        if mapped is not None and self.umsicht.blind_zurueck(self.world.scene, q):
            return False, umsehen.BLIND
        if ding is not None:
            return self.aufrecht(q, ding, attached, margin)
        return self.drive(q, attached=attached, margin=margin)

    def tragen(self, scene, attached, margin=ABSTAND, ding=None):
        """Take the held object away from the surface, after the robot has driven straight back and stands still: (done, text).

        With ding (aufrecht.Ding) into the pose in which the robot drives, upright all the way. Without: to „Tragen“, as before.

        scene: with the edge measured anew (Flaeche.in_szene), however far away it is now. What the camera saw has moved away with
        it, so the arm still goes only where it saw free space. Without a map, or if the robot has turned or stands at
        another surface, everything behind the edge is blocked. What stands beside the robot (Flaeche.platz) is still there,
        unless scene knows better. What still hangs over the surface comes straight back first, as if the robot drove on. If
        not done, the arm keeps still in front of the edge or above. attached: as in check_path.
        """
        start, haut = self.planer.start(self.joints), attached[0][2]
        if not np.all(np.isfinite(start)):
            return False, 'der Arm meldet keine Winkel'
        self.kette = []                                 # they lead through where the surface is now
        alt, vorher = next((b for b in self.tables if b.name == karte.Karte.name), None), self.world.scene
        tisch, jetzt = (next(b for b in s.obstacles if b.name == 'tisch') for s in (vorher, scene))
        weg = scene.table_front_x - vorher.table_front_x
        if flaeche.seiten(scene) is None and flaeche.seiten(vorher) is not None:
            # Was neben ihm stand, steht noch dort. Er fuhr gerade, nur etwas zur Seite. Neu messen kann er mit dem Arm davor nicht.
            aussen, innen, hinten = flaeche.seiten(vorher)
            scene = flaeche.mit_seiten(scene, (min(aussen + umsehen.WANDERT, -flaeche.PLATZ),
                                               max(innen - umsehen.WANDERT, flaeche.PLATZ), hinten + weg))
        if alt is None or abs(jetzt.yaw - tisch.yaw) > GERADE[0] or abs(scene.table_top_z - vorher.table_top_z) > GERADE[1]:
            alt, weg = karte.Karte(scene), 0.0
        self._umsicht_bereit()
        eigene, moveit_map = self.umsicht.nach_fahrt(alt, weg, start, haut)
        self.use(replace(scene, obstacles=scene.obstacles + (eigene,)), moveit_map)
        zu_weit = self.umsicht.ueber_der_kante(eigene, start, haut) + DAVOR
        if zu_weit > 0:                                 # if there is no straight way, a free one may do
            punkt = self.world.arm.links(start)[-1].reshape(4, 4) @ self.world.arm.grasp
            zurueck = self.planer.pose(punkt[:3, 3] - [zu_weit, 0.0, 0.0], griff.quat_from_matrix(punkt[:3, :3]),
                                       start=start, linear=True)
            if zurueck.ok and self.enough_room('Zurückziehen', zurueck, margin, attached):
                self.near(zurueck, attached=attached, margin=margin)            # is it free on the way, too?
                self.run(zurueck, attached=attached)
        # Everything blocked has grown by WANDERT already, so of what nobody saw it is enough to keep out.
        if ding is not None:
            return self.aufrecht(aufrecht.fahrhaltung(ding.neigung), ding, attached, margin, seen_only=True)
        return self.drive(griffablauf.TRAGEN, attached=attached, margin=margin, seen_only=True)

    def ohne_karte(self):
        """The present scene without a map."""
        scene = self.world.scene
        return replace(scene, obstacles=tuple(b for b in scene.obstacles if b.name != karte.Karte.name))

    def pictures(self, frames=3):
        """Median depth image from where the arm stands now: (camera pose, image, number of images, filter for the fingers)."""
        depths = [depth_of(m) for m in self._fresh(frames)]
        if not depths:
            raise RuntimeError('kein Tiefenbild nach dem Halt')
        depths = np.stack(depths)
        seen = (depths > 0).sum(axis=0) * 2 > len(depths)               # a pixel counts if most images have a value there
        depth = np.nanmedian(np.where(~seen, 0.0, np.where(depths > 0, depths, np.nan)), axis=0)
        cam = self.world.arm.camera(self.joints)
        return cam, self.world.trim(depth, cam), len(depths), self.world.gripper_filter(self.world.arm.link6(self.joints))

    def _on_joints(self, msg):
        if all(n in msg.name for n in JOINTS):
            stellen = [msg.name.index(n) for n in JOINTS]
            self.joints = np.array([msg.position[i] for i in stellen])
            if self.momente is not None and len(msg.effort) == len(msg.name):
                self.momente.append((self.joints, [msg.effort[i] for i in stellen]))

    def spin(self, seconds):
        """Wait seconds in the node's clock (simulation time in lockstep), at most 10 x seconds + 10 s wall clock."""
        clock = self.node.get_clock()
        end = clock.now().nanoseconds + int(seconds * 1e9)
        wall_end = time.monotonic() + 10.0 * seconds + 10.0
        while clock.now().nanoseconds < end and time.monotonic() < wall_end:
            self.planer.check_abbruch()
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def stand(self, seconds=0.5):
        """Angles and joint torques of the resting arm, averaged, for weighing (gewicht.Waage)."""
        self.momente = []
        self.spin(seconds)
        gemessen, self.momente = self.momente, None
        if len(gemessen) < 5:
            raise gewicht.NichtGewogen('der Arm meldet keine Momente')
        return gewicht.Stand(*(tuple(np.mean([g[k] for g in gemessen], axis=0)) for k in (0, 1)))

    def view_pose(self, target, looks, extra=()):
        """Joint angles of the first reachable, free camera pose looking at target."""
        return blick.find_view(self.world, target, looks, extra, start=self.joints)

    def drive(self, q, extra=(), skip=(), attached=(), margin=ABSTAND, tries=(MIT_LUFT, OHNE_LUFT), seen_only=False):
        """Plan to joint angles q from the controller's set point, check, drive.

        The path keeps margin from table, robot body and objects, see plan(). margin=0: contact is all that counts, as
        it was before. seen_only: see plan(). Without power the arm reports no angles (NaN). MoveIt 2.12 can crash on these, so it is not asked.
        """
        start = self.planer.start(self.joints)
        if not np.all(np.isfinite(start)):
            return False, 'der Arm meldet keine Winkel'
        result, near = self.plan(q, start, extra, skip, attached, margin, tries, seen_only)
        if near is not None:
            return False, f'keine Bahn mit {margin * 1000:.0f} mm Abstand, {near[0]} käme bis auf ' \
                          f'{near[2] * 1000:.0f} mm an {near[1]}'
        return self.run(result, extra, skip, attached)

    def zurueck(self, q, extra=()):
        """With an empty hand to joint angles q, if need be first back the way the arm came: (done, text).

        After letting go, something in the map may be nearer than margin to the arm, and then no path keeps it. In the series of 90
        grasps the arm stood still above the table three times until somebody helped (2027-01-01). But through that space it came. So it
        goes back to where it looked last, and tries from there. The robot must not have moved since umsehen() began.
        """
        done, text = self.drive(q, extra=extra, tries=GRIFF if self._gekommen() else (MIT_LUFT, OHNE_LUFT))
        while not done and self.ein_stueck_zurueck():
            done, text = self.drive(q, extra=extra, tries=GRIFF)
            text = f'erst ein Stück auf demselben Weg, dann {text}'
        return done, text

    def ein_stueck_zurueck(self):
        """Drive the path that leads here back to where it began, see zurueck(): done. What it let go of stands where it stood then."""
        path = self._gekommen()
        return path is not None and self.planer.drive_back(path, free_from=path.free_from(back=True))

    def _gekommen(self):
        """The path of its way to the object that ends where the arm stands now, None if there is none."""
        here = np.asarray(self.planer.start(self.joints), float)
        return next((p for p in self.kette if np.abs(np.subtract(p.end, here)).max() <= SAME_POINT), None)

    def plan(self, q, start, extra=(), skip=(), attached=(), margin=ABSTAND, tries=(MIT_LUFT, OHNE_LUFT), seen_only=False):
        """(path, None) if it keeps margin, else (path, where it is too near). No path at all: (failed result, None).

        OMPL shortens its paths until they graze what is in the way: half of them came too near. So MoveIt first plans
        with table and objects grown by margin. That fails where the start or the goal is nearer by itself. Then it
        plans without, and the first path counts that comes no nearer than its start and goal.
        tries: how often it plans in each way. Without any path each try takes up to 15 s.
        seen_only: margin only to what somebody saw or measured. Of unseen space the arm just keeps out, see air().
        """
        if margin <= 0:
            return self.planer.joints(list(q), start=start)[0], None
        grown = [szene.grown(b, margin) for b in (*self.tables, *extra)]
        best = None
        for n in range(sum(tries)):
            result, _ = self.planer.joints(list(q), start=start, extra=grown if n < tries[0] else (),
                                           pilz=n in (0, tries[0]))         # ein zweites Mal käme dieselbe Bahn heraus
            near = self.near(result, extra, skip, attached, margin) if result.ok else None
            if near is not None and seen_only and result.clear and all(result.clear):
                near = None
            if result.ok and near is None:
                return result, None
            if best is None or result.ok:
                best = result, near
        return best

    def near(self, result, extra=(), skip=(), attached=(), margin=ABSTAND):
        """(link, body, distance in m) where the path comes nearer than margin, else None. result then knows where it is clear."""
        spots = along(self.world.geometry, self.world.scene, JOINTS, result.positions, margin, extra=extra,
                      skip=self.skip | set(skip), attached=attached)
        result.clear = None
        if margin >= ABSTAND:
            result.clear = [True] * len(result.positions)
            for i, q, near in spots:
                result.clear[i] = result.clear[i] and self.air(q, near, attached)
        return nearest(spots, margin)

    def air(self, q, near, attached=()):
        """Is the arm free at q, does it have 1 cm to everything it knows (contracts/frei.md)? near: what clearances() found there.

        What nobody has seen counts as blocked in the map. Of that the arm only has to keep out, as on its way to a grasp.
        """
        to_map = min((d for (_, body), d in near.items() if body == karte.Karte.name), default=ABSTAND)
        if to_map < karte.ZELLE / 2 or any(d < ABSTAND for (_, body), d in near.items() if body != karte.Karte.name):
            return False
        if to_map >= ABSTAND:
            return True
        mapped = next(b for b in self.world.scene.obstacles if b.name == karte.Karte.name)
        if self.seen is None or self.seen[0] is not mapped:
            self.seen = mapped, mapped.nur_belegtes()
        return not clearances(self.world.geometry, replace(self.world.scene, obstacles=(self.seen[1],)), JOINTS, q, ABSTAND,
                              attached=attached)

    def enough_room(self, step, result, margin=ABSTAND, attached=()):
        """For plan_grasp: Does the arm keep margin from table and robot body, start and end included?

        Of the way to the pre-grasp only its end counts, because umsehen() plans that way again, with margin. To the map it only has to
        stay out of every blocked cell: umsehen.py looked for the grasp with margin, more to what it saw than to what it
        did not see, and MoveIt's angles differ by a hair, which can put a point into the next cell.
        """
        poses = [result.end] if step == 'Vorgriff' else result.positions
        near = (pair for q in poses for pair in clearances(self.world.geometry, self.world.scene, JOINTS, q, margin,
                                                           skip=self.skip, attached=attached).items())
        return not any(distance < (karte.ZELLE / 2 if body == karte.Karte.name else margin) for (_, body), distance in near)

    def touches(self, result, extra=(), skip=(), attached=()):
        """What the arm would touch on this path, or '': The check of run(). Whoever plans a path for later asks here before setting out."""
        hit = check_path(self.world.geometry, self.world.scene, JOINTS, result.positions, extra=extra, skip=self.skip | set(skip),
                         attached=attached)
        return '' if hit is None else f'Bahn träfe {hit[2]} mit {hit[1]}'

    def run(self, result, extra=(), skip=(), attached=()):
        """Check a planned path on its own and drive exactly it. attached: what the arm carries, see check_path.

        It may have been planned long before, like the steps in found.plan, but the arm has to stand where it begins.
        """
        if not result.ok:
            return False, f'kein Weg ({result})'
        beside = np.abs(np.subtract(self.planer.start(self.joints), result.positions[0])).max()
        if not beside <= SAME_POINT:                    # also if the arm reports no angles (NaN)
            return False, f'der Arm steht {np.degrees(beside):.1f}° neben dem Anfang dieser Bahn'
        hit = self.touches(result, extra, skip, attached)
        if hit:
            return False, hit
        done = self._execute(result)
        self.last = result if done else None
        return done, f'{result.pipeline.split("_")[0]}, {result.duration:.1f} s'

    def drive_back(self):
        """Drive the last path back to where it began, for example to put an object back where it was: (done, text).

        Between other things a new path is hard to find. This one was planned and checked, and it holds both ways.
        """
        result, self.last = self.last, None
        if result is None or not self.planer.drive_back(result, free_from=result.free_from(back=True)):
            return False, 'der Arm steht nicht am Ende seiner letzten Bahn'
        return True, f'denselben Weg, {result.duration:.1f} s'

    def arbeitet(self):
        """From now on the arm works: It is about to touch something. The guard no longer reports it as free (contracts/frei.md).

        run() says so by itself before a path without clearance. Said earlier, the power board knows it before the arm moves.
        """
        return self.planer.announce()

    def frei_hier(self, extra=(), skip=(), attached=()):
        """The arm stands still where work ended, for example with the object above the surface. True if it has clearance there.

        Then the guard reports it as free again. After a path from drive() it does so without this.
        """
        q = self.planer.start(self.joints)
        near = clearances(self.world.geometry, self.world.scene, JOINTS, q, ABSTAND, extra=extra, skip=self.skip | set(skip),
                          attached=attached)
        return self.air(q, near, attached) and self.planer.announce([self.planer.reference() or self.joints])

    def _execute(self, result):
        from moveit_msgs.msg import MoveItErrorCodes
        return self.planer.execute(result, free_from=result.free_from()) == MoveItErrorCodes.SUCCESS

    def measure(self, hint, kind, frames=3):
        """Measure at hint from where the arm stands now, median over a few depth images.

        Only images taken after the arm came to rest count, by their time stamp. An image can arrive a second
        late, and seen from the new joint angles an old one puts the table centimetres off.
        """
        results = []
        for msg in self._fresh(frames):
            cam = self.world.arm.camera(self.joints)
            depth = self.world.trim(depth_of(msg), cam)
            world_pts = self.world.camera.points(depth) @ cam[:3, :3].T + cam[:3, 3]
            results.append(messen.measure(world_pts, hint, kind, self.world.cfg,
                                          self.world.gripper_filter(self.world.arm.link6(self.joints)),
                                          self.world.scene.table_top_z, view=(self.world.camera, cam, depth)))
        good = [r for r in results if r.ok]
        if not good:
            return results[-1] if results else messen.Measurement(False, 'kein Tiefenbild nach dem Halt')
        return messen.median_of(good)

    def _fresh(self, frames):
        """Depth images taken after the arm came to rest, by their time stamp, at most as many as arrive in 20 s."""
        self.spin(1.0)
        out, seen = [], self.node.get_clock().now().nanoseconds
        end = time.time() + 20.0
        while len(out) < frames and time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.02)
            taken = Time.from_msg(self.depth.header.stamp).nanoseconds if self.depth else 0
            if taken > seen:
                seen = taken
                out.append(self.depth)
        return out
