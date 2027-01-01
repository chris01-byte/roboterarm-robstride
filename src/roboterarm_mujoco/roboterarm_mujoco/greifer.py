"""Greifen mit Kontakt: Finger, Tisch und Gegenstände im selben MuJoCo-Modell wie der Arm (M2).

MujocoGreifer ist der Greifer der Attrappe: Servo mit Steuertabelle, Spindel, Stromgrenze und
Strommessung an der Versorgung stehen unverändert in roboterarm_greifer.attrappe. Ersetzt ist nur, woher
die Kraft an den Fingern kommt. MuJoCo rechnet sie aus dem Kontakt.

MujocoWelt ist MujocoArm mit Greifer, Tisch, Körper des Roboters und Gegenständen. Die Gegenstände liegen
auf dem Tisch, werden geschoben, geklemmt, rutschen und kippen von selbst. Es gibt keine Regel, die sie
festhält. Für das, was welt_node meldet (M3), hat sie dieselben Namen wie Welt der Attrappe.
"""
import math
from dataclasses import dataclass

import mujoco
import numpy as np
import yaml

from roboterarm_greifer import kinematik as kin
from roboterarm_greifer.attrappe import Attrappe, Greifer, reibwert

from . import modell
from .arm import MujocoArm

GREIFER_TAKT = 5            # so viele Schritte von 1 ms je Schritt der Spindel, wie die Attrappe mit 200 Hz
KIPPGRENZE = math.radians(20.0)     # so weit aus der Senkrechten gilt ein Gegenstand als umgefallen
KONTAKT_N = 0.3             # ab dieser Normalkraft liegt ein Pad an
STOSS_N = 2.0               # ab dieser Kraft gilt es als Stoß, wenn der Arm Tisch, Körper oder sich selbst berührt
BEWEGT = 1e-4               # ab so viel m oder rad gilt ein Gegenstand als bewegt und wird neu gemeldet
ZUG_M_S = 0.25              # so schnell zieht lose() einen Gegenstand aus den Backen
ZUG_S = 0.02                # Zeitkonstante dieses Zugs


def lade_greifer_cfg(path=None):
    """greifer.yaml, die Quelle für Steifigkeit, Reibwert, Massen und den Servo."""
    path = path or modell._paket_verzeichnis('roboterarm_greifer') / 'config' / 'greifer.yaml'
    with open(path, encoding='utf-8') as f:
        return yaml.safe_load(f)


class MujocoGreifer(Greifer):
    """Servo, Spindel und Gestänge der Attrappe. Die Kraft je Finger setzt MujocoWelt nach jedem Schritt."""

    def __init__(self, cfg, close_dir=1, **kwargs):
        super().__init__(cfg, close_dir, **kwargs)
        self.kraft = 0.0            # N je Finger, Mittel beider Finger, aus den Stellern in MuJoCo
        self.anliegend = 0          # so viele Finger drücken gegen etwas: 0, 1 oder 2
        self.s_jetzt = self.s()     # Fingerweg in mm zum aktuellen Spindelstand

    def finger_force(self, s=None):
        """Kraft je Finger, N. Für einen gedachten Fingerweg s wächst sie mit der Steifigkeit der anliegenden
        Finger. Liegt nichts an, ist sie null: Wo der nächste Gegenstand steht, weiß nur MuJoCo."""
        if s is None:
            return self.kraft
        return max(0.0, self.kraft + self.k * self.anliegend / 2.0 * (self.s_jetzt - s))

    def step(self, dt, now=None):
        super().step(dt, now)
        self.s_jetzt = self.s()


class ServoAnschluss(Attrappe):
    """Der Servo am Pseudo-Terminal, ohne eigene Physik: Die rechnet, wer die Welt hält.

    Pakete vom Treiber und Schritte der Physik teilen sich die Sperre lock.
    """

    def __init__(self, greifer, lock, link=None):
        self._sperre = lock
        super().__init__(greifer, link=link)

    @property
    def lock(self):
        return self._sperre

    @lock.setter
    def lock(self, _eigene):
        """Attrappe legt sich beim Bauen eine eigene Sperre an. Hier gilt die gemeinsame."""

    def _physics(self):
        """Nichts: MujocoWelt.step rechnet Servo, Spindel und Finger mit."""


@dataclass
class Gegenstand:
    """Ein Gegenstand der Welt. Lage und Zustand liest MujocoWelt aus MuJoCo."""
    kind: str
    name: str
    koerper: str                    # Name des Körpers im Modell
    state: str = 'steht'            # steht, gehalten, gefallen, weg


class MujocoWelt(MujocoArm):
    """Arm, Greifer, Szene und Gegenstände in einem Modell. Gleiche Schnittstelle wie FakeArm, dazu greifer."""

    def __init__(self, config, urdf_xml, sim, start=None, werte=None, netze=True, greifer_cfg=None, szene=None):
        self.greifer_cfg = greifer_cfg or lade_greifer_cfg()
        if szene is None:
            from roboterarm_planning import szene as planung
            szene = planung.load()
        self.szene = szene
        self.greifer = MujocoGreifer(self.greifer_cfg, close_dir=self.greifer_cfg['servo']['richtung'])
        self.objects = {}
        self.held = None
        self._geaendert, self._gemeldet = True, {}
        super().__init__(config, urdf_xml, sim, start, werte, netze)
        m = self.model
        self._pads = np.array([m.geom(n + '_pad').id for n in modell.FINGER])
        self._fingergeoms = [{m.geom(n + '_pad').id, m.geom(n + '_ruecken').id} for n in modell.FINGER]
        self._steller = np.array([m.actuator(n + '_spindel').id for n in modell.FINGER])
        self._finger_q = np.array([m.jnt_qposadr[m.joint(n + '_s').id] for n in modell.FINGER])
        self._finger_z = np.array([m.jnt_qposadr[m.joint(n + '_z').id] for n in modell.FINGER])
        self._padreibung = m.geom_friction[self._pads].copy()
        self._art_von = {m.body(n).id: art for art, namen in self._namen.items() for n in namen}
        self._teile = self._armteile()
        self._umgebung = {i: m.geom(i).name[len(modell.SZENE):] for i in range(m.ngeom)
                          if m.geom(i).name.startswith(modell.SZENE)}
        self._ist_arm, self._ist_umgebung = np.zeros(m.ngeom, bool), np.zeros(m.ngeom, bool)
        self._ist_arm[list(self._teile)], self._ist_umgebung[list(self._umgebung)] = True, True
        self._kraft6 = np.zeros(6)
        self.stoesse, self._stoss_an = {}, set()    # (Teil, worauf) -> [Anzahl, größte Kraft N, zuletzt bei s]
        self._verliert = None       # beim Verlieren: (Gegenstand, Ende)
        self._griff = m.body(modell.GREIFPUNKT).id
        self._fahrend, self.verschoben = int(m.body(modell.UMGEBUNG).mocapid[0]), (0.0, 0.0)
        self._lenker = [[k for k in range(m.nbody) if m.body(k).name.startswith(modell.LENKER)
                         and m.body(k).name.endswith(f'_{f + 1}')] for f in range(2)]
        self._takt, self._kraftsumme = 0, np.zeros(2)
        self._s_alt = self._s_neu = self.greifer.s_jetzt
        self._frei = {}             # Art -> freie Plätze
        for art, namen in self._namen.items():
            self._frei[art] = list(namen)
        for k, name in enumerate(n for namen in self._namen.values() for n in namen):
            self._parken(name, k)
        self._finger_setzen()
        self.aktualisieren()

    def _modell(self, urdf_xml, config, sim, werte, netze):
        spec, self._namen = modell.baue_welt(urdf_xml, config, sim, self.greifer_cfg, self.szene, kin, werte, netze)
        return spec.compile()

    # ---- Finger ----------------------------------------------------------------------------------------

    def _finger_setzen(self):
        """Stellt die Finger ohne Schwung auf den Spindelstand, für den Anfang."""
        s = self.greifer.s_jetzt
        self.data.qpos[self._finger_q] = s / 1000.0
        self.data.qpos[self._finger_z] = kin.pad_shift(s)
        self.data.ctrl[self._steller] = s / 1000.0

    def _vor_schritt(self, h):
        if self._takt == 0:
            self.greifer.step(GREIFER_TAKT * h)
            self._s_alt, self._s_neu = self._s_neu, self.greifer.s_jetzt
        # Dazwischen fährt das Ziel gleichmäßig, sonst käme die Kraft in Stufen von mehreren Newton.
        anteil = (self._takt + 1) / GREIFER_TAKT
        self.data.ctrl[self._steller] = (self._s_alt + anteil * (self._s_neu - self._s_alt)) / 1000.0
        if self._verliert is not None:
            self._herausziehen()

    def _nach_schritt(self, h):
        self._stoesse_suchen()                      # in jedem Schritt, ein Schlag dauert nur wenige ms
        self._kraftsumme += -self.data.actuator_force[self._steller]        # positiv: der Finger drückt zu
        self._takt += 1
        if self._takt < GREIFER_TAKT:
            return
        kraft, self._kraftsumme = self._kraftsumme / GREIFER_TAKT, np.zeros(2)
        self._takt = 0
        liegt_an, haelt = self._kontakte()
        self.greifer.anliegend = int(sum(liegt_an))
        self.greifer.kraft = float(np.maximum(kraft, 0.0).mean()) if any(liegt_an) else 0.0
        self._zustaende(haelt)

    def _armteile(self):
        """Kollisionskörper, die sich mit dem Arm bewegen: Nummer -> Name des Glieds."""
        m, out = self.model, {}
        erstes = m.jnt_bodyid[m.joint(self.joints[0].name).id]
        for i in range(m.ngeom):
            k = m.geom_bodyid[i]
            while k and k != erstes:
                k = m.body_parentid[k]
            if k and m.geom_contype[i]:
                out[i] = m.body(m.geom_bodyid[i]).name
        return out

    def _stoesse_suchen(self):
        """Merkt sich, wo der Arm Tisch, Körper oder sich selbst berührt. Der Gegenstand und Pad an Pad gehören zum
        Greifen und zählen nicht."""
        d, an = self.data, set()
        if d.ncon:
            g1, g2 = d.contact.geom1[:d.ncon], d.contact.geom2[:d.ncon]
            arm1, arm2 = self._ist_arm[g1], self._ist_arm[g2]
            for i in np.flatnonzero(arm1 & (arm2 | self._ist_umgebung[g2]) | arm2 & self._ist_umgebung[g1]):
                teil, worauf = (int(g1[i]), int(g2[i])) if arm1[i] else (int(g2[i]), int(g1[i]))
                paar = self._teile[teil], self._teile.get(worauf) or self._umgebung[worauf]
                mujoco.mj_contactForce(self.model, d, int(i), self._kraft6)
                kraft = float(self._kraft6[0])
                if kraft < STOSS_N or set(paar) <= set(modell.FINGER):
                    continue
                eintrag = self.stoesse.setdefault(paar, [0, 0.0, 0.0])
                if paar not in self._stoss_an:
                    eintrag[0], eintrag[2] = eintrag[0] + 1, self.time
                eintrag[1] = max(eintrag[1], kraft)
                an.add(paar)
        self._stoss_an = an

    def _kontakte(self):
        """Je Finger, ob er gegen etwas drückt, und welche Gegenstände an beiden Pads anliegen."""
        d = self.data
        liegt_an, beruehrt = [False, False], [set(), set()]
        kraft = np.zeros(6)
        for i in range(d.ncon):
            g1, g2 = int(d.contact.geom1[i]), int(d.contact.geom2[i])
            for f, geoms in enumerate(self._fingergeoms):
                if g1 in geoms or g2 in geoms:
                    mujoco.mj_contactForce(self.model, d, i, kraft)
                    if kraft[0] > 0.0:
                        liegt_an[f] = True
                    if kraft[0] > KONTAKT_N:
                        anderer = g2 if g1 in geoms else g1
                        beruehrt[f].add(int(self.model.geom_bodyid[anderer]))
        self._reibung_anpassen(beruehrt[0] | beruehrt[1])
        return liegt_an, beruehrt[0] & beruehrt[1]

    def _reibung_anpassen(self, beruehrt):
        """Auf Pappe greifen die Backen besser als auf glattem Metall (reibwert_je_art in greifer.yaml).

        MuJoCo nimmt für den Kontakt den Reibwert der Pads, deshalb bekommen sie den des Gegenstands, den sie berühren,
        bei mehreren den kleinsten. Ohne Berührung gilt der für alles Übrige.
        """
        if self._verliert is None:
            arten = [self._art_von[k] for k in beruehrt if k in self._art_von]
            self.model.geom_friction[self._pads, 0] = min((reibwert(self.greifer_cfg, a) for a in arten),
                                                          default=self._padreibung[0, 0])

    def lenker_stellen(self):
        """Dreht die Lenker des Greifers passend zum Fingerweg. Nur für die Ansicht, ohne Einfluss auf die Physik."""
        for k in range(len(modell.FINGER)):
            s = float(np.clip(1000.0 * self.data.qpos[self._finger_q[k]], kin.S_MIN_MECH, kin.S_STOP))
            w = (-1 if k == 0 else 1) * modell.lenker_winkel(kin, s)
            for koerper in self._lenker[k]:
                self.model.body_quat[koerper] = [math.cos(w / 2), 0.0, math.sin(w / 2), 0.0]

    def fingerkraft(self):
        """Kraft je Finger im letzten Schritt, N."""
        return np.maximum(-self.data.actuator_force[self._steller], 0.0)

    def greiflage(self):
        """Lage des Greifpunkts, 4x4, im Rahmen arm_base_link."""
        t = np.eye(4)
        t[:3, :3] = self.data.xmat[self._griff].reshape(3, 3)
        t[:3, 3] = self.data.xpos[self._griff]
        return t

    # ---- Gegenstände -----------------------------------------------------------------------------------

    def _adressen(self, koerper):
        k = self.model.joint(koerper).id
        return int(self.model.jnt_qposadr[k]), int(self.model.jnt_dofadr[k])

    def _parken(self, koerper, k=0):
        a, v = self._adressen(koerper)
        self.data.qpos[a:a + 3] = modell.parkplatz(k)
        self.data.qpos[a + 3:a + 7] = [1.0, 0.0, 0.0, 0.0]
        self.data.qvel[v:v + 6] = 0.0
        self.model.body_gravcomp[self.model.body(koerper).id] = 1.0
        self.model.geom_rgba[self.model.geom(koerper).id, 3] = 0.0

    def place(self, placements):
        """Neue Gegenstände, [Art, Name, x, y, Drehung] und auf Wunsch Unterkante und Masse in kg. Alle alten sind weg."""
        platz = {art: len(namen) for art, namen in self._namen.items()}
        for p in placements:
            platz[p[0]] = platz.get(p[0], 0) - 1
            if platz[p[0]] < 0:                              # vor dem Aufräumen: Ein Fehler lässt alles, wie es war
                raise ValueError(f'kein Platz im Modell für {p[0]} {p[1]}, siehe plaetze_je_art in mujoco.yaml')
        self._verloren()
        alle = [n for namen in self._namen.values() for n in namen]
        for k, name in enumerate(alle):
            self._parken(name, k)
        self._frei = {art: list(namen) for art, namen in self._namen.items()}
        self.objects, self.held = {}, None
        for p in placements:
            art, name, x, y, drehung = p[:5]
            unten = float(p[5]) if len(p) > 5 and p[5] is not None else self.oben
            koerper = self._frei[art].pop(0)
            a, _v = self._adressen(koerper)
            self.data.qpos[a:a + 3] = [float(x), float(y), unten + self.szene.objects[art]['hoehe'] / 2]
            self.data.qpos[a + 3:a + 7] = [math.cos(drehung / 2), 0.0, 0.0, math.sin(drehung / 2)]
            self.model.body_gravcomp[self.model.body(koerper).id] = 0.0
            self.model.geom_rgba[self.model.geom(koerper).id, 3] = 1.0
            self._masse_setzen(koerper, float(p[6]) if len(p) > 6 else self.greifer_cfg['attrappe']['massen_kg'][art])
            self.objects[name] = Gegenstand(art, name, koerper)
        self.changed = True
        self.aktualisieren()

    @property
    def oben(self):
        """Höhe der Fläche, m."""
        return self.szene.table_top_z + self.verschoben[1]

    def umgebung_setzen(self, vor, hoch):
        """Die Fläche steht jetzt so viel weiter weg und höher als am Anfang (sim/umgebung). Was darauf steht, fährt mit.

        In kleinen Schritten, etwa 5 mm: Stößt sie dabei an den Arm, zählt das wie jeder Stoß.
        """
        dx, dz = vor - self.verschoben[0], hoch - self.verschoben[1]
        self.verschoben = vor, hoch
        self.data.mocap_pos[self._fahrend] = [vor, 0.0, hoch]
        for o in self.objects.values():
            if o.state != 'weg' and o.name != self.held:
                a, _v = self._adressen(o.koerper)
                self.data.qpos[a] += dx
                self.data.qpos[a + 2] += dz
        self.changed = True

    def _masse_setzen(self, koerper, kg):
        k = self.model.body(koerper).id
        anteil = kg / self.model.body_mass[k]
        if abs(anteil - 1.0) < 1e-9:
            return
        # Masse, Trägheit und was MuJoCo beim Übersetzen daraus rechnet. Der Körper hängt an nichts anderem.
        for werte in (self.model.body_mass, self.model.body_inertia, self.model.body_subtreemass):
            werte[k] *= anteil
        self.model.body_invweight0[k] /= anteil
        _a, v = self._adressen(koerper)
        self.model.dof_invweight0[v:v + 6] /= anteil
        self.model.dof_M0[v:v + 6] *= anteil

    def lage(self, name):
        """Lage eines Gegenstands, 4x4: Ursprung in der Mitte, z entlang seiner Achse."""
        k = self.model.body(self.objects[name].koerper).id
        t = np.eye(4)
        t[:3, :3], t[:3, 3] = self.data.xmat[k].reshape(3, 3), self.data.xpos[k]
        return t

    def neigung(self, name):
        """Winkel der Achse gegen die Senkrechte, rad."""
        return math.acos(min(1.0, abs(float(self.lage(name)[2, 2]))))

    def unterkante(self, name):
        """Höhe des tiefsten Punkts, m."""
        o, t = self.objects[name], self.lage(name)
        form = self.szene.objects[o.kind]
        achse = t[2, :3]                                     # z-Anteile der Körperachsen
        if form['form'] == 'zylinder':
            halb = form['hoehe'] / 2 * abs(achse[2]) + form['durchmesser'] / 2 * math.hypot(achse[0], achse[1])
        else:
            halb = (form['tiefe'] * abs(achse[0]) + form['breite'] * abs(achse[1]) + form['hoehe'] * abs(achse[2])) / 2
        return float(t[2, 3] - halb)

    def _zustaende(self, haelt):
        """steht, gehalten, gefallen oder weg, aus der Lage und den Kontakten."""
        self.held = None
        for o in self.objects.values():
            if o.state == 'weg':
                continue
            k = self.model.body(o.koerper).id
            if self.data.xpos[k][2] < self.szene.floor_z - 0.5:
                neu = 'weg'                                   # neben dem Boden ins Leere gefallen
                self._parken(o.koerper, k)
            elif k in haelt:
                neu, self.held = 'gehalten', o.name
            elif self.neigung(o.name) > KIPPGRENZE or self.unterkante(o.name) < self.oben - 0.01:
                neu = 'gefallen'
            else:
                neu = 'steht'
            if neu != o.state:
                o.state, self.changed = neu, True

    def listing(self):
        """Wie Welt.listing der Attrappe: [Art, Name, x, y, Drehung, Unterkante]."""
        out = []
        for o in self.objects.values():
            if o.state == 'weg':
                continue
            t = self.lage(o.name)
            out.append([o.kind, o.name, round(float(t[0, 3]), 5), round(float(t[1, 3]), 5),
                        round(math.atan2(t[1, 0], t[0, 0]), 5), round(self.unterkante(o.name), 5)])
        return out

    def lagen(self):
        """Volle Lage je Gegenstand: [Art, Name, x, y, z, qx, qy, qz, qw, Zustand], die Mitte in arm_base_link."""
        out = []
        for o in self.objects.values():
            if o.state != 'weg':
                k = self.model.body(o.koerper).id
                w, x, y, z = (float(v) for v in self.data.xquat[k])
                out.append([o.kind, o.name, *(round(float(v), 5) for v in self.data.xpos[k]),
                            *(round(v, 6) for v in (x, y, z, w)), o.state])
        return out

    @property
    def changed(self):
        """Hat sich seit der letzten Meldung etwas geändert oder bewegt? Auf False setzen heißt: ist gemeldet."""
        if self._geaendert:
            return True
        return any(np.abs(self.lage(n) - alt).max() > BEWEGT for n, alt in self._gemeldet.items())

    @changed.setter
    def changed(self, wert):
        self._geaendert = bool(wert)
        if not wert:
            self._gemeldet = {n: self.lage(n) for n, o in self.objects.items() if o.state != 'weg'}

    def held_mass(self):
        """Masse des gehaltenen Gegenstands. Er hängt wirklich an den Fingern, als Nutzlast zählt er nicht."""
        return float(self.model.body(self.objects[self.held].koerper).mass[0]) if self.held else 0.0

    def lose(self, sekunden=0.5):
        """Fehlerfall für Prüfungen: Der gehaltene Gegenstand rutscht wirklich heraus.

        So lange haben die Pads keine Reibung, und ein leichter Zug in Anfahrrichtung holt ihn aus den Backen.
        Ohne den Zug rutschte er nach kleinem Hub nur auf den Tisch und klemmte dort weiter zwischen ihnen.
        """
        if not self.held:
            return False
        self._verloren()
        self.model.geom_friction[self._pads] = 0.0
        self._verliert = (self.objects[self.held], self.time + sekunden)
        return True

    def _herausziehen(self):
        o, ende = self._verliert
        if self.time >= ende or o.state == 'weg':
            self._verloren()
            return
        _a, v = self._adressen(o.koerper)
        vorn = self.greiflage()[:3, 2]
        fehlt = max(0.0, ZUG_M_S - float(self.data.qvel[v:v + 3] @ vorn))
        self.data.qfrc_applied[v:v + 3] = self.model.body(o.koerper).mass[0] * fehlt / ZUG_S * vorn

    def _verloren(self):
        """Beendet das Verlieren: kein Zug mehr, die Pads greifen wieder."""
        if self._verliert is not None:
            _a, v = self._adressen(self._verliert[0].koerper)
            self.data.qfrc_applied[v:v + 3] = 0.0
            self.model.geom_friction[self._pads] = self._padreibung
            self._verliert = None
