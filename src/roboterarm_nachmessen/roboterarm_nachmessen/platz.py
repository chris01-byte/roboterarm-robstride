"""Wo kann der Arm abstellen, was er hält? Ohne ROS.

Es gilt dasselbe wie beim Greifen (umsehen.py): Hinter der Kante ist alles gesperrt, bis die Handkamera es frei gesehen hat.
Nur hält der Greifer jetzt etwas. Es steht der Kamera im Weg, und es soll senkrecht bleiben. Deshalb kommen nur Haltungen in
Frage, in denen es senkrecht steht (roboterarm_planning.aufrecht), und jeder Blick wird so gewählt, dass er an ihm vorbei
möglichst viel vom Fehlenden zeigt.

Fest steht nur, was er am Platz selbst braucht: gerade hinunter, und mit offener Hand gerade zurück. Den Weg darüber sucht er
nach jedem Blick neu durch alles, was er schon frei gesehen hat. Unter dem Gegenstand muss die Platte selbst zu sehen gewesen
sein: Neben einem runden Tisch ist auch alles frei.
"""
import math
from collections import Counter
from dataclasses import dataclass, field, replace

import numpy as np
from scipy import ndimage

from roboterarm_planning import aufrecht, erreichbar, flaeche, griff, szene
from roboterarm_planning import karte as karten
from roboterarm_planning.pruefung import duenner

from . import messen
from .umsehen import BLOCK, Bedarf, _bildpunkt

UMKREIS = 0.15                  # m um die gewünschte Stelle, wenn der Auftrag nichts anderes sagt
TIEF, SEITLICH = (0.05, 0.22), (-0.20, 0.10)    # m hinter der Kante und neben der Schulter: Dort sucht er
AM_LIEBSTEN = 0.10, -0.05       # m hinter der Kante und neben der Schulter, wenn der Auftrag keine Stelle nennt
RAND = 0.02                     # m: So weit bleibt sein Rand von der Kante weg
RUNDUM = 0.010                  # m um ihn herum muss die Platte zu sehen sein, mindestens GENUG davon
GENUG = 0.90
RASTER = 0.03                   # m zwischen zwei Stellen
HOCH = 0.04                     # m, so hoch hält er ihn über dem Platz, bevor er gerade hinuntergeht
BLICKE = 12                     # öfter sieht er nicht hin, meist reichen fünf bis sieben
STELLEN = 12                    # so viele mögliche Stellen vergleicht er: Welcher fehlt am wenigsten?
VORRAT, IM_BILD, GENAU, VERSUCHE = 60000, 1500, 100, 4      # gewürfelte Haltungen, davon grob geschätzt, genau geschätzt, angefahren
PROBEN = 300                    # Zellen zum Schätzen
WEGSUCHE_S = 2.0                # so lange sucht er einen Weg zu der Haltung, aus der es über den Platz geht
ANLAEUFE = 3                    # so viele Wege legt er für eine freie Stelle zur Prüfung vor
EINSTIEGE, WEGE = 400, 3        # so viele Haltungen davor vergleicht er grob, so viele Wege von dort über den Platz genau
AM_PLATZ = 2.0                  # so viel wichtiger ist, was am Platz selbst noch fehlt, als was auf dem Weg dorthin fehlt
WENIG = 0.03                    # ein Blick, der weniger vom Fehlenden zeigt, lohnt nicht
JE_RAD = 0.05                   # so viel mehr muss ein Blick zeigen, wenn sich ein Gelenk dafür 1 rad weiter dreht
BILDER = 3                      # aus so vielen Bildern mittelt der Arm eines (ablauf.Looker.pictures)
UEBER = 0.05                    # m: So hoch über der Fläche ist die Kamera mindestens
HOEHE = 0.015                   # m um die gemessene Höhe liegen Punkte der Platte


@dataclass
class Stelle:
    """Eine Stelle, an der er stehen könnte, und wie der Arm dorthin kommt."""
    ort: tuple                  # (x, y)
    griff: griff.Grasp          # position: der Greifpunkt, wenn er steht, lift: darüber, pre: dorthin geht die leere Hand zurück
    haltungen: list             # Winkel dazu, von pre über position bis lift, wie erreichbar.Pruefer.strecken
    masken: tuple = None        # der Raum am Platz selbst, siehe umsehen.Umsicht.raum
    hinein: tuple = None        # (Winkel von einer Haltung davor bis über den Platz, der Raum dafür), wenn dort nichts mehr auftaucht

    @property
    def darueber(self):
        return np.asarray(self.haltungen[-1])


@dataclass
class Platz:
    """Was bei der Suche herauskam. Ohne stelle sagt grund, woran es lag."""
    grund: str = ''
    stelle: Stelle = None
    weg: np.ndarray = None      # Winkel von einem seiner Blicke, meist dem letzten, bis über den Platz, der Gegenstand senkrecht
    bahn: object = None         # derselbe Weg, geprüft und mit Zeiten (planer.Result), wenn der Aufrufer das tut
    hoehe: float = None         # m, so hoch hat die Handkamera die Platte dort gesehen
    karte: karten.Karte = None
    fuer_moveit: karten.Karte = None
    erreichbar: bool = False    # Käme er irgendwo hin, wenn sonst nichts da wäre?
    blicke: int = 0
    unbekannt: list = field(default_factory=list)       # je Blick: so viele Zellen fehlten davor noch


def stellen(scene, ding, wunsch=None, umkreis=UMKREIS):
    """Stellen (x, y) auf der Fläche, die beste zuerst."""
    tisch = next(b for b in scene.obstacles if b.name == 'tisch')
    hinein, quer = np.array([math.cos(tisch.yaw), math.sin(tisch.yaw)]), np.array([-math.sin(tisch.yaw), math.cos(tisch.yaw)])
    kante = scene.table_front_x * hinein[0]                     # Lot von der Schulter
    vorn = max(TIEF[0], ding.radius + RAND)
    if wunsch is None:
        t, s = np.meshgrid(np.arange(vorn, TIEF[1], RASTER), np.arange(SEITLICH[0], SEITLICH[1] + 1e-9, RASTER), indexing='ij')
        rang = np.abs(t - AM_LIEBSTEN[0]) + 0.5 * np.abs(s - AM_LIEBSTEN[1])
    else:
        mitte = np.array([np.dot(wunsch[:2], hinein) - kante, np.dot(wunsch[:2], quer)])
        n = int(umkreis / RASTER)
        t, s = np.meshgrid(mitte[0] + RASTER * np.arange(-n, n + 1), mitte[1] + RASTER * np.arange(-n, n + 1), indexing='ij')
        rang = np.hypot(t - mitte[0], s - mitte[1])
        rang = np.where((rang <= umkreis + 1e-9) & (t >= vorn - 1e-9), rang, np.inf)
    folge = [i for i in np.argsort(rang, axis=None, kind='stable') if np.isfinite(rang.flat[i])]
    return [tuple((kante + t.flat[i]) * hinein + s.flat[i] * quer) for i in folge]


def bild_davon(world, haut):
    """Tiefenbild, in dem nur die eigenen Finger und der gehaltene Gegenstand stehen, sonst etwas ganz Fernes. haut: Punkte auf
    ihm im Rahmen arm_grasp_point, höchstens 3 mm auseinander."""
    kamera, lage = world.camera, np.linalg.inv(world.arm.camera_nominal) @ world.arm.grasp
    p = haut @ lage[:3, :3].T + lage[:3, 3]
    p = p[p[:, 2] > 0.01]
    u, v = _bildpunkt(kamera, p)
    im_bild = (u >= 0) & (u < kamera.width) & (v >= 0) & (v < kamera.height)
    tiefe = np.full((kamera.height, kamera.width), np.inf)
    np.minimum.at(tiefe, (v[im_bild], u[im_bild]), p[im_bild, 2])
    return np.minimum(world.gripper_depth(), ndimage.minimum_filter(tiefe, 11))         # so dicht liegen die Punkte im Bild


class Blicke:
    """Haltungen mit senkrechtem Gegenstand und was die Kamera aus ihnen sieht."""

    def __init__(self, umsicht, scene, ding, eigenes_bild, zufall):
        self.umsicht, self.world, self.bild = umsicht, umsicht.world, eigenes_bild
        arm = self.world.arm
        q4 = arm.lower[:4] + zufall.random((VORRAT, 4)) * (arm.upper[:4] - arm.lower[:4])
        q = aufrecht.mit_hand(arm, q4, ding.neigung, math.pi / 2)
        q = q[np.isfinite(q).all(axis=1)]
        lagen = arm.links(q)[-1] @ arm.camera_nominal
        gut = (lagen[:, 2, 3] > scene.table_top_z + UEBER) & (lagen[:, 2, 2] < 0.2)
        self.q, self.lagen = q[gut], lagen[gut]
        grob = eigenes_bild[BLOCK // 2::BLOCK, BLOCK // 2::BLOCK] < 1.0
        self._davor = ndimage.binary_dilation(grob, np.ones((3, 3)))
        self.schon, self.platte_bis = set(), 0.95 * karten.Karte.platte_bis(self.world.camera, BILDER)

    def _schaetzen(self, zellen, niedrig, nummern):
        """Welchen Anteil dieser Zellen hätte jede Haltung im Bild, nicht verdeckt durch Finger und Gegenstand?"""
        k, out = self.world.camera, np.zeros(len(nummern))
        for teil in np.array_split(np.arange(len(nummern)), max(1, len(nummern) // 500)):
            lagen = self.lagen[nummern[teil]]
            p = (zellen[None] - lagen[:, None, :3, 3]) @ lagen[:, :3, :3]
            z = np.maximum(p[..., 2], 1e-6)
            u, v = (np.clip(f * p[..., i] / z + c, -1e6, 1e6).astype(int) for i, f, c in ((0, k.fx, k.cx), (1, k.fy, k.cy)))
            ok = ((p[..., 2] > k.min_range) & (p[..., 2] < np.where(niedrig, self.platte_bis, 0.95 * k.max_range)) & (u >= BLOCK) & (u < k.width - BLOCK)
                  & (v >= BLOCK) & (v < k.height - BLOCK))
            ok &= ~self._davor[np.clip(v // BLOCK, 0, self._davor.shape[0] - 1), np.clip(u // BLOCK, 0, self._davor.shape[1] - 1)]
            out[teil] = ok.mean(axis=1)
        return out

    def beste(self, karte, raum, gesucht, von):
        """Die besten freien Haltungen, um Unbekanntes zu sehen: ihre Nummern, beste zuerst. gesucht: [(Maske, Gewicht)]."""
        gesucht = [(b, wert) for b, wert in ((Bedarf(karte, maske), wert) for maske, wert in gesucht) if b.offen]
        if not gesucht:
            return []
        summe, nummern = sum(wert for _, wert in gesucht), np.setdiff1d(np.arange(len(self.q)), list(self.schon))
        weg = JE_RAD * np.abs(self.q[nummern] - von).max(axis=1)
        zeigt = np.zeros(len(nummern))
        for bedarf, wert in gesucht:
            proben = np.linspace(0, len(bedarf.zellen) - 1, min(PROBEN, len(bedarf.zellen))).astype(int)
            zeigt += wert / summe * self._schaetzen(bedarf.zellen[proben], bedarf.niedrig[proben], nummern)
        folge = np.argsort(weg - zeigt, kind='stable')[:IM_BILD]
        nummern = nummern[folge][zeigt[folge] > WENIG]
        nummern = nummern[raum.frei(self.q[nummern], nur_grob=True)][:GENAU] if len(nummern) else nummern
        if not len(nummern):
            return []
        zeigt = sum(wert / summe * np.array([bedarf.zeigt(self.world.camera, self.lagen[n], self.bild, self.platte_bis) for n in nummern])
                    for bedarf, wert in gesucht)
        folge = np.argsort(JE_RAD * np.abs(self.q[nummern] - von).max(axis=1) - zeigt, kind='stable')
        aus = []
        for i in folge:
            if zeigt[i] > WENIG and raum.frei(self.q[nummern[i]])[0]:
                aus.append(int(nummern[i]))
                if len(aus) == VERSUCHE:
                    break
        return aus


class Suche:
    """Sucht einen Platz auf der Fläche der Szene (ohne Karte) für das, was der Arm hält."""

    def __init__(self, umsicht, scene, ding, haut, start, huelle=None, karte=None, zufall=None):
        """start: Winkel, in denen der Arm jetzt steht. haut: pruefung.held_surface. karte: was er von hier schon gesehen hat."""
        self.umsicht, self.world, self.scene, self.ding = umsicht, umsicht.world, scene, ding
        self.haut, self.start = np.asarray(haut, float), np.asarray(start, float)
        self.grob = duenner(self.haut, 0.008)
        self.huelle, self.zufall = huelle or aufrecht.Huelle(self.world.geometry), zufall or np.random.default_rng()
        self.karte = karte or karten.Karte(scene)
        self.blicke = Blicke(umsicht, scene, ding, bild_davon(self.world, self.haut), self.zufall)
        self.punkte = []                                        # je Bild (Entfernung, Punkte der Platte), das nächste zuerst
        self._raeume, self.fest = {}, aufrecht.Abstandsfeld(scene.obstacles)
        self.wo_er_war, self._freie, self._frei_nach = self.start[None], None, None

    # ---- Stellen -----------------------------------------------------------------------------------------------------

    def _raum(self, art):
        """aufrecht.Raum mit der Karte: 'gesehen' sperrt nur, wo etwas steht, 'alles' auch, was niemand gesehen hat.

        In Ungesehenes darf MoveIts gröbere Hülle ragen, der wirkliche Arm nicht (umsehen.Wege.fuer_moveit).
        """
        if self._raeume.get(art, (None,))[0] != self.karte.bilder:
            belegt = self.karte.nur_belegtes()
            scene = replace(self.scene, obstacles=self.scene.obstacles + (belegt if art == 'gesehen' else self.karte,))
            self._raeume[art] = self.karte.bilder, aufrecht.Raum(self.world, scene, self.ding, self.haut, self.huelle, belegt, fest=self.fest)
        return self._raeume[art][1]

    def kandidaten(self, orte):
        """Alle Arten, ihn an diesen Orten abzustellen, die beste zuerst, und woran die übrigen scheitern."""
        oben, grad = self.scene.table_top_z, math.degrees(self.ding.neigung)
        griffe = [(ort, g) for ort in orte for g in griff.candidates(ort, oben + self.ding.unten, HOCH) if abs(g.pitch_deg - grad) < 0.5
                  and math.dist(g.pre, g.position) > griff.PRE_GRASP - 1e-6]
        strecken = self.umsicht.pruefer.strecken([g for _, g in griffe])
        gruende = Counter(grund for _, _, grund in strecken if grund)
        return [Stelle(ort, g, haltungen) for (ort, g), (_, haltungen, grund) in zip(griffe, strecken) if not grund], gruende

    def _koerper(self, stelle):
        """Der Gegenstand, wenn er dort steht."""
        d = self.ding
        return szene.Cylinder('ziel', (*stelle.ort, self.scene.table_top_z + 0.001 + d.hoehe / 2), d.radius, d.hoehe - 0.002)

    def _einrichten(self, stelle):
        """Welchen Raum braucht er am Platz selbst? '' oder warum es dort nicht geht."""
        grund = self.umsicht.pruefer.stoesst(self.scene, stelle.haltungen, self._koerper(stelle))
        if grund:
            return grund
        vor = erreichbar.HERAN + 1
        stelle.masken = self.umsicht.raum(self.karte, ((stelle.haltungen[vor - 1:], self.grob), (stelle.haltungen[:vor], None)))
        return '' if stelle.masken is not None else 'der Platz liegt am Rand dessen, was er überblickt'

    def _hinein(self, stelle, von):
        """Sorgt für stelle.hinein: Von welcher Haltung vor der Fläche aus führt der Weg über den Platz durch am wenigsten Ungesehenes?

        Verglichen werden Hunderte, in denen der Arm schon sein darf, je gerade in J1 bis J4 bis über den Platz: erst grob mit
        wenigen Punkten, die besten genau. False: Es gibt keinen, etwas steht im Weg.
        """
        q = np.vstack([self.wo_er_war, self._frei()])
        nah = np.argsort(np.abs(q[:, :4] - stelle.darueber[:4]).max(axis=1), kind='stable')[:EINSTIEGE]
        q = q[np.unique(np.append(np.arange(len(self.wo_er_war)), nah))]
        suche, belegt, alles = aufrecht.Wegsuche(self._raum('gesehen'), self.zufall), self._raum('gesehen'), self._raum('alles')
        geht, ungesehen = belegt.gerade(q, stelle.darueber, alles.sperre[0])
        beste = []
        for i in np.flatnonzero(geht)[np.argsort(ungesehen[geht], kind='stable')][:3 * WEGE]:
            weg = suche.fertig([q[i], stelle.darueber])
            if weg is None or not alles.frei(q[i])[0]:
                continue
            raum = self.umsicht.raum(self.karte, ((weg, self.grob),))
            if raum is not None and not (raum[0] & (self.karte.zustand == karten.BELEGT)).any():
                beste.append((weg, raum))
                if len(beste) == WEGE:
                    break
        stelle.hinein = min(beste, key=lambda w: int((w[1][1] & (self.karte.zustand == karten.UNBEKANNT)).sum()), default=None)
        return stelle.hinein is not None

    def _frei(self):
        """Haltungen aus dem Vorrat, in denen der Arm nach dem letzten Bild schon sein darf, grob geprüft."""
        if self._frei_nach != self.karte.bilder:
            self._frei_nach, q = self.karte.bilder, self.blicke.q
            self._freie = q[self._raum('alles').frei(q, nur_grob=True)]
        return self._freie

    def _bis_darueber(self, stelle, von):
        """Der ganze Weg von dort, wo er steht, durch lauter gesehenen Raum bis über den Platz, oder None."""
        weg, raum = stelle.hinein
        if (raum[1] & (self.karte.zustand == karten.UNBEKANNT)).any() or not self._raum('alles').frei(weg).all():
            return None
        if np.abs(weg[0] - von).max() < 1e-6:
            return weg
        davor = aufrecht.Wegsuche(self._raum('alles'), self.zufall).suchen(von, weg[0], sekunden=WEGSUCHE_S)
        return None if davor is None else np.vstack([davor, weg[1:]])

    def _fehlt(self, stelle):
        """Maske der Zellen am Platz, die er noch sehen muss, None, wenn dort etwas steht oder keine Platte ist."""
        frei, gesehen, _ = stelle.masken
        if (frei & (self.karte.zustand == karten.BELEGT)).any():
            return None
        fehlt = gesehen & (self.karte.zustand == karten.UNBEKANNT)
        fuss = self._fuss(stelle)
        if not fehlt.any() and self.karte.platte[fuss].mean() < GENUG:
            return None                                         # alles frei gesehen, aber keine Platte darunter
        return fehlt

    def _fuss(self, stelle):
        """Säulen der Karte unter dem Gegenstand und RUNDUM."""
        mitte = self.karte.lokal([[*stelle.ort, self.scene.table_top_z]])[0]
        i, j, _ = self.karte.achsen()
        return (np.hypot(i - mitte[0], j - mitte[1]) < self.ding.radius + RUNDUM)[:, :, 0]

    def hoehe(self, stelle):
        """So hoch hat die Kamera die Platte unter dieser Stelle gesehen, m. None: zu wenig davon."""
        for _, p in self.punkte:
            nah = p[np.hypot(p[:, 0] - stelle.ort[0], p[:, 1] - stelle.ort[1]) < self.ding.radius + 0.02]
            if len(nah) >= 200:
                return float(np.median(nah[:, 2]))
        return None

    # ---- die Suche ---------------------------------------------------------------------------------------------------

    def suchen(self, fahren, aufnehmen, wunsch=None, umkreis=UMKREIS, planen=lambda platz: True, bericht=lambda text: None):
        """Sieht sich um, bis der Weg zu einer Stelle ganz bekannt ist, und gibt sie zurück (Platz).

        fahren(q, scene): bringt den Arm senkrecht dorthin, True, wenn er da ist. aufnehmen(): wie bei umsehen.erkunden.
        planen(platz): lässt den Rest planen, bevor sich etwas über die Fläche bewegt. Geht das nicht, sucht er weiter.
        bericht(text): sagt nach jedem Blick, was noch fehlt.
        """
        out, scene = Platz(karte=self.karte), self.scene
        offen, gruende = self.kandidaten(stellen(scene, self.ding, wunsch, umkreis))
        im_rennen, von, bestaetigt = [], self.start, False
        while True:
            fehlt = {id(s): self._fehlt(s) for s in im_rennen}
            im_rennen = [s for s in im_rennen if fehlt[id(s)] is not None]
            while offen and len(im_rennen) < STELLEN:
                s = offen.pop(0)
                grund = self._einrichten(s)
                if not grund:
                    fehlt[id(s)] = self._fehlt(s)
                    grund = 'dort steht etwas, oder die Platte ist zu Ende' if fehlt[id(s)] is None else ''
                if grund:
                    gruende[grund] += 1
                else:
                    im_rennen.append(s)
            out.erreichbar |= bool(im_rennen)
            if not im_rennen:
                out.grund = out.grund or f'keine Stelle: {dict(gruende.most_common(3))}'
                return out
            im_rennen.sort(key=lambda s: int(fehlt[id(s)].sum()))
            out.unbekannt.append(int(fehlt[id(im_rennen[0])].sum()))
            for s in [s for s in im_rennen if not fehlt[id(s)].any()][:3]:
                if not self._hinein(s, von):
                    im_rennen.remove(s)
                    continue
                for _ in range(ANLAEUFE):
                    out.weg = self._bis_darueber(s, von)
                    if out.weg is None:
                        break
                    out.stelle, out.hoehe = s, self.hoehe(s)
                    out.fuer_moveit = self.umsicht.fuer_moveit(self.karte, ((out.weg, self.grob),), s.masken[2])
                    if planen(out):
                        out.grund = ''
                        return out
                    out.stelle, out.grund = None, 'kein Weg zu einer freien Stelle'
                else:
                    im_rennen.remove(s)
            if not im_rennen:
                continue
            if out.blicke == BLICKE:
                out.grund = out.grund or f'nach {BLICKE} Blicken fehlen für die beste Stelle noch {out.unbekannt[-1]} Zellen'
                return out
            beste = im_rennen[0]
            if not self._hinein(beste, von):
                out.grund = out.grund or 'kein Weg über eine freie Stelle'
                im_rennen.remove(beste)
                continue
            unterwegs = beste.hinein[1][1] & (self.karte.zustand == karten.UNBEKANNT)
            bericht(f'nach {out.blicke} Blicken {len(im_rennen)} Stellen, es fehlen {out.unbekannt[-1]} Zellen dort, {int(unterwegs.sum())} auf dem Weg')
            for n in self.blicke.beste(self.karte, self._raum('alles'), ((fehlt[id(beste)], AM_PLATZ), (unterwegs, 1.0)), von):
                self.blicke.schon.add(n)
                if fahren(self.blicke.q[n], replace(scene, obstacles=scene.obstacles + (self.karte,))):
                    von = self.blicke.q[n]
                    self.wo_er_war = np.vstack([self.wo_er_war, von])
                    break
            else:                                               # diese Stelle ist nicht einzusehen, eine andere vielleicht
                out.grund = 'kein Blick zeigt, was für eine Stelle noch fehlt'
                im_rennen.remove(beste)
                continue
            bestaetigt = self._ansehen(aufnehmen, bestaetigt)
            out.blicke += 1

    def _ansehen(self, aufnehmen, bestaetigt):
        """Ein Bild eintragen. bestaetigt: Hat er die Fläche schon in der gemessenen Höhe gesehen?"""
        lage, tiefe, bilder, eigenes = aufnehmen()
        world = self.world
        zur_hand = np.linalg.inv(lage @ np.linalg.inv(world.arm.camera_nominal) @ world.arm.grasp)

        def meins(p):
            return eigenes(p) | self.ding.innen(p @ zur_hand[:3, :3].T + zur_hand[:3, 3], 0.008)
        self.karte.sehen(world.camera, lage, tiefe, bilder, meins)
        gesehen = world.camera.points(tiefe) @ lage[:3, :3].T + lage[:3, 3]
        gesehen = gesehen[~meins(gesehen)]
        ebene = messen.table_plane(gesehen, self.scene.table_top_z, sure=bestaetigt)
        if ebene is not None:
            n, abstand = ebene
            mitte = np.array([self.scene.table_front_x + AM_LIEBSTEN[0], AM_LIEBSTEN[1]])
            flaeche.kamera_stimmt(self.scene, (abstand - n[:2] @ mitte) / n[2])
            bestaetigt = True
        platte = gesehen[np.abs(gesehen[:, 2] - self.scene.table_top_z) < HOEHE]
        weit = float(np.median(np.linalg.norm(platte - lage[:3, 3], axis=1))) if len(platte) else np.inf
        self.punkte = sorted(self.punkte + [(weit, platte)], key=lambda bild: bild[0])      # aus der Nähe misst sie genauer
        return bestaetigt
