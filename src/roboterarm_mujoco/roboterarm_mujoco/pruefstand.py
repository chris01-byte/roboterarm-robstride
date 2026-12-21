"""Prüfstand ohne ROS für MujocoWelt: greifen, heben und halten in Simulationszeit.

Er bedient Arm und Greifer so, wie es sonst Treiber und Regler tun, nur ohne Fäden und ohne Wanduhr.
Zwei gleiche Läufe enden deshalb genau gleich.

  Arm      Sollwerte alle 10 ms als CAN-Rahmen an die Motor-Attrappen, mit kp und kd aus motoren.yaml.
           Dazu das Moment gegen die Schwerkraft des leeren Arms, damit die Hand dort steht, wo die
           Prüfung sie braucht. Der echte Regler hat diese Vorsteuerung noch nicht (A5).
  Greifer  schreibt die Register des Servos wie homemy_gripper: Lageregelung mit Stromgrenze.

Nur für Prüfungen, Studien und die Vorführung. Es ist kein echter Motor beteiligt.
"""
import math

import mujoco
import numpy as np

from roboterarm_greifer import kinematik as kin
from roboterarm_greifer import xl330 as x
from roboterarm_planning import griff, griffablauf
from roboterarm_robstride import protocol as p
from roboterarm_robstride.waechter import momentgrenzen_rahmen

from . import modell

DT = 0.001
VORGRIFF_M = griff.PRE_GRASP


class KeinGriff(RuntimeError):
    """Für diesen Platz gibt es keine erreichbare, freie Greiflage."""


class Pruefstand:
    def __init__(self, welt, bei_schritt=None):
        self.welt = welt
        self.bei_schritt = bei_schritt              # wird nach jeder Millisekunde gerufen, für Messung und Ansicht
        self.soll = welt.q.copy()
        self._takt = 0
        self._kopie = mujoco.MjData(welt.model)
        self.unten = np.array([j.lower for j in welt.joints])
        self.oben = np.array([j.upper for j in welt.joints])

    # ---- Arm -------------------------------------------------------------------------------------------

    def freigeben(self):
        """Wie Wächter und Treiber: Momentgrenzen schreiben, Überwachung einstellen, freigeben."""
        w, host = self.welt, self.welt.config.host_id
        for frame in momentgrenzen_rahmen({j.can_id: j.limit_torque for j in w.joints}, host):
            w.handle(frame)
        for j in w.joints:
            w.handle(p.make_write_param(j.can_id, host, p.PARAM_CAN_TIMEOUT, w.config.watchdog_ticks))
            w.handle(p.make_enable(j.can_id, host))
        self.soll = w.q.copy()

    def _sollwerte(self):
        w = self.welt
        schwerkraft = w.data.qfrc_bias[w._dadr]
        for j, winkel, moment in zip(w.joints, self.soll, schwerkraft):
            vor = j.direction * moment / j.gear_ratio
            w.handle(p.make_motion(j.can_id, j.profile, j.motor_position(winkel), 0.0, vor, j.kp, j.kd))

    def schritt(self):
        if self._takt % 10 == 0:
            self._sollwerte()
        self._takt += 1
        self.welt.step(DT)
        if self.bei_schritt is not None:
            self.bei_schritt()

    def halte(self, sekunden):
        for _ in range(int(round(sekunden / DT))):
            self.schritt()

    def fahre(self, weg, sekunden):
        """Fährt die Stützpunkte weg (Gelenkwinkel) nacheinander ab, weich an- und auslaufend."""
        punkte = np.array([self.soll] + [np.asarray(q, float) for q in weg])
        laenge = np.concatenate([[0.0], np.cumsum(np.abs(np.diff(punkte, axis=0)).max(axis=1) + 1e-9)])
        n = max(1, int(round(sekunden / DT)))
        for k in range(1, n + 1):
            t = k / n
            strecke = (10 * t ** 3 - 15 * t ** 4 + 6 * t ** 5) * laenge[-1]
            self.soll = np.array([np.interp(strecke, laenge, punkte[:, i]) for i in range(punkte.shape[1])])
            self.schritt()

    # ---- Greiflagen ------------------------------------------------------------------------------------

    def lage_bei(self, q):
        """Lage des Greifpunkts bei den Gelenkwinkeln q, 4x4."""
        m, d, w = self.welt.model, self._kopie, self.welt
        d.qpos[:] = w.data.qpos
        d.qpos[w._qadr] = q
        mujoco.mj_kinematics(m, d)
        k, t = m.body(modell.GREIFPUNKT).id, np.eye(4)
        t[:3, :3], t[:3, 3] = d.xmat[k].reshape(3, 3), d.xpos[k]
        return t

    def loese(self, lage, start, schritte=300):
        """Gelenkwinkel, bei denen der Greifpunkt in lage (4x4) steht, von start aus. None: nicht erreicht."""
        m, d, w = self.welt.model, self._kopie, self.welt
        koerper = m.body(modell.GREIFPUNKT).id
        jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        q, ziel, dreh = np.array(start, float), np.asarray(lage, float), np.zeros(3)
        for _ in range(schritte):
            d.qpos[:] = w.data.qpos
            d.qpos[w._qadr] = q
            mujoco.mj_kinematics(m, d)
            mujoco.mj_comPos(m, d)
            fehl = ziel[:3, :3] @ d.xmat[koerper].reshape(3, 3).T
            quat = np.zeros(4)
            mujoco.mju_mat2Quat(quat, fehl.flatten())
            mujoco.mju_quat2Vel(dreh, quat, 1.0)
            e = np.concatenate([ziel[:3, 3] - d.xpos[koerper], 0.2 * dreh])
            if np.abs(e).max() < 1e-6:
                return q
            mujoco.mj_jacBody(m, d, jp, jr, koerper)
            j = np.vstack([jp[:, w._dadr], 0.2 * jr[:, w._dadr]])
            dq = j.T @ np.linalg.solve(j @ j.T + 1e-6 * np.eye(6), e)
            q = np.clip(q + np.clip(dq, -0.2, 0.2), self.unten, self.oben)
        return None

    def beruehrungen(self, q, oeffnung, ohne=()):
        """Paare von Körpern, die sich mit dem Arm in q und so weit offenem Greifer berühren."""
        m, d, w = self.welt.model, self._kopie, self.welt
        d.qpos[:] = w.data.qpos
        d.qpos[w._qadr] = q
        s = kin.s_of_opening(oeffnung)
        d.qpos[w._finger_q], d.qpos[w._finger_z] = s / 1000.0, kin.pad_shift(s)
        mujoco.mj_forward(m, d)
        arm = {m.body(m.jnt_bodyid[m.joint(j.name).id]).name for j in w.joints} | set(modell.FINGER)
        out = set()
        for i in range(d.ncon):
            g = [int(d.contact.geom1[i]), int(d.contact.geom2[i])]
            namen = [m.body(m.geom_bodyid[k]).name if m.geom_bodyid[k] else m.geom(k).name for k in g]
            if set(namen) & arm and not set(namen) & set(ohne):
                out.add(tuple(sorted(namen)))
        return out

    def umweg(self, von, nach, oeffnung=0.085, hoch=0.12):
        """Weg von einer Stellung zur anderen: hoch, hinüber, herunter. Jeder Punkt ist auf Berührung geprüft.

        Hoch geht es je Seite bis zu hoch m, und nur so weit, wie der Arm die Hand gerade halten kann.
        """
        def hochgefahren(q):
            t, weg = self.lage_bei(q), [np.asarray(q, float)]
            for h in np.arange(0.01, hoch + 1e-9, 0.01):
                ziel = t.copy()
                ziel[2, 3] += h
                neu = self.loese(ziel, weg[-1])
                if neu is None or np.abs(neu - weg[-1]).max() > 0.5:
                    break
                weg.append(neu)
            return weg
        auf, ab = hochgefahren(von), hochgefahren(nach)
        weg = auf + [(1 - a) * auf[-1] + a * ab[-1] for a in np.linspace(0.0, 1.0, 21)[1:-1]] + ab[::-1]
        stoesse = {paar for q in weg for paar in self.beruehrungen(q, oeffnung)}
        if stoesse:
            raise KeinGriff(f'kein freier Weg über dem Tisch, Berührungen: {sorted(stoesse)}')
        return weg

    def griff_fuer(self, name, oeffnung=0.085, heben=0.03, versatz=0.0, hoehe=None):
        """Sucht Vorgriff, Anfahrt und Anheben zu einem stehenden Gegenstand, wie griffablauf ohne MoveIt.

        versatz: so weit steht die Hand quer neben der Mitte, in Richtung der Backen (für Prüfungen).
        Gibt die Wege als Gelenkwinkel zurück: vorgriff, anfahrt, heben.
        """
        w = self.welt
        for g in self._kandidaten(name, heben, hoehe):
            quer = versatz * g.rotation[:, 1]
            punkte = {k: np.array(v) + quer for k, v in (('pre', g.pre), ('griff', g.position), ('lift', g.lift))}
            for start in griffablauf.SEEDS:
                wege = self._wege(g.rotation, punkte, np.array(start), oeffnung, w.objects[name].koerper)
                if wege is not None:
                    return dict(wege, griff=g)
        raise KeinGriff(f'keine freie Greiflage für {name} bei {np.round(w.lage(name)[:3, 3], 3)}')

    def _kandidaten(self, name, heben, hoehe):
        """Greiflagen aus der Planung. An einem Quader steht die Hand quer zur Schmalseite."""
        w = self.welt
        t, form = w.lage(name), w.szene.objects[w.objects[name].kind]
        hoehe = float(np.clip(form['hoehe'] / 2, 0.03, 0.06)) if hoehe is None else hoehe
        lagen = griff.candidates(t[:2, 3], w.unterkante(name) + hoehe, lift=heben)
        if form['form'] == 'zylinder':
            return lagen
        # Die Schmalseite (tiefe) liegt auf der x-Achse des Quaders. Die Anfahrt steht senkrecht darauf,
        # von den beiden Richtungen die, die eher von der Schulter weg zeigt.
        gier = math.atan2(t[1, 0], t[0, 0]) + math.pi / 2
        if math.cos(gier - math.atan2(t[1, 3], t[0, 3])) < 0:
            gier += math.pi
        out = []
        for g in (k for k in lagen if k.yaw_deg == 0):
            dreh = griff.grasp_rotation(gier, math.radians(g.pitch_deg))
            out.append(griff.Grasp(0, g.pitch_deg, g.position, dreh,
                                   tuple(np.array(g.position) - griff.PRE_GRASP * dreh[:, 2]), g.lift))
        return out

    def _wege(self, drehung, punkte, start, oeffnung, koerper):
        def lage(punkt):
            t = np.eye(4)
            t[:3, :3], t[:3, 3] = drehung, punkt
            return t
        q = self.loese(lage(punkte['pre']), start)
        if q is None or self.beruehrungen(q, oeffnung):
            return None
        out = {'vorgriff': [q]}
        for name, von, nach in (('anfahrt', 'pre', 'griff'), ('heben', 'griff', 'lift')):
            weg = []
            for a in np.linspace(0.1, 1.0, 10):
                neu = self.loese(lage((1 - a) * punkte[von] + a * punkte[nach]), q)
                if neu is None or np.abs(neu - q).max() > 0.5:
                    return None
                # beim Zustellen steht der Gegenstand zwischen den Fingern, beim Heben hängt er daran
                if self.beruehrungen(neu, oeffnung, ohne=(koerper,)):
                    return None
                q = neu
                weg.append(q)
            out[name] = weg
        return out

    # ---- Greifer ---------------------------------------------------------------------------------------

    def _schreibe(self, register, wert):
        fehler = self.welt.greifer.servo._write(register[0], x.to_bytes(int(wert), register[1]))
        if fehler:
            raise RuntimeError(f'Servo lehnt Register {register[0]} ab: {fehler}')

    def servo_ein(self):
        """Wie der Treiber beim Freigeben: Lageregelung mit Stromgrenze, Moment an."""
        self._schreibe(x.TORQUE_ENABLE, 0)
        self._schreibe(x.OPERATING_MODE, x.MODE_CURRENT_POSITION)
        self._schreibe(x.CURRENT_LIMIT, round(self.welt.greifer_cfg['servo']['stromgrenze_a'] / x.CURRENT_UNIT))
        self._schreibe(x.TORQUE_ENABLE, 1)

    def _ziel(self, s, strom_a, drehzahl):
        sv = self.welt.greifer.servo
        self._schreibe(x.PROFILE_VELOCITY, max(1, round(drehzahl / x.VELOCITY_UNIT)))
        self._schreibe(x.GOAL_CURRENT, max(1, round(strom_a / x.CURRENT_UNIT)))
        self._schreibe(x.GOAL_POSITION, round(self.welt.greifer.shaft_of(s) - sv.turn_offset + sv.get(x.HOMING_OFFSET)))

    def _bis_stillstand(self, hoechstens=15.0):
        """Wartet, bis der Servo 0,15 s lang steht."""
        ruhig = 0
        for k in range(int(hoechstens / DT)):
            self.schritt()
            ruhig = ruhig + 1 if abs(self.welt.greifer.servo.velocity) < 1e-9 else 0
            if k > 50 and ruhig > 150:
                return
        raise RuntimeError('der Greifer kommt nicht zur Ruhe')

    def oeffne(self, oeffnung=0.085, drehzahl=60.0):
        self._ziel(kin.s_of_opening(oeffnung), self.welt.greifer_cfg['fahren']['strom_a'], drehzahl)
        self._bis_stillstand()

    def spanne(self, kraft, hoechstens=20.0):
        """Stellt die Spindel ohne Servo so, dass jeder Finger genau mit kraft N drückt. Für die Rutschgrenze:
        Der Servo kann so kleine Kräfte über seine Stromgrenze nur grob einstellen."""
        g = self.welt.greifer
        self._schreibe(x.TORQUE_ENABLE, 0)
        s, ruhig = g.s_jetzt, 0
        for k in range(int(hoechstens / DT)):
            if k % 5 == 0:
                fehlt = kraft - g.finger_force()
                s -= float(np.clip(0.2 * fehlt / g.k, -0.05, 0.05)) if g.anliegend == 2 else 0.02
                g.servo.shaft = g.shaft_of(s)
                ruhig = ruhig + 1 if g.anliegend == 2 and abs(fehlt) < 0.002 * kraft else 0
            self.schritt()
            if ruhig > 40:
                return g.finger_force()
        raise RuntimeError(f'{kraft} N nicht erreicht, zuletzt {g.finger_force():.2f} N')

    def greife(self, kraft, drehzahl=60.0):
        """Schließt mit der Stromgrenze, die im Stand kraft N je Finger ergibt, und geht auf Haltestrom."""
        g = self.welt.greifer
        strom = g.input_current(kin.current_for_force(kraft, 20.0))
        self._ziel(-1.0, strom, drehzahl)
        self._bis_stillstand()
        self.strom_beim_griff = g.servo.current
        self._schreibe(x.GOAL_CURRENT, round(min(strom, self.welt.greifer_cfg['greifen']['haltestrom_a']) / x.CURRENT_UNIT))
        self.halte(0.1)
        return g.finger_force()
