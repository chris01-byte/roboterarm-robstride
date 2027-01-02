"""Wo kann der Arm abstellen, was er hält? Ohne ROS.

Es gilt dasselbe wie beim Greifen (umsehen.py): Hinter der Kante ist alles gesperrt, bis die Handkamera es frei gesehen hat.
Nur hält der Greifer jetzt etwas. Es steht der Kamera im Weg, und es soll senkrecht bleiben. Deshalb kommen nur Haltungen in
Frage, in denen es senkrecht steht (roboterarm_planning.aufrecht), und jeder Blick wird so gewählt, dass er an ihm vorbei
möglichst viel vom Fehlenden zeigt.

Fest steht nur, was er am Platz selbst braucht: gerade hinunter, und mit offener Hand gerade zurück. Den Weg darüber sucht er
nach jedem Blick neu, in einem Netz aus senkrechten Haltungen (aufrecht.Wegenetz): den durch am wenigsten Ungesehenes. Unter dem
Gegenstand muss die Platte selbst zu sehen gewesen sein: Neben einem runden Tisch ist auch alles frei.
"""
import math
from collections import Counter
from dataclasses import dataclass, field, replace

import numpy as np
from scipy import ndimage

from roboterarm_planning import aufrecht, erreichbar, flaeche, griff, szene
from roboterarm_planning import karte as karten
from roboterarm_planning.pruefung import fill_in

from . import messen
from .umsehen import BLOCK, Bedarf, _bildpunkt

UMKREIS = 0.15                  # m um die gewünschte Stelle, wenn der Auftrag nichts anderes sagt
TIEF, SEITLICH = (0.05, 0.22), (-0.20, 0.10)    # m hinter der Kante und neben der Schulter: Dort sucht er
AM_LIEBSTEN = 0.10, -0.05       # m hinter der Kante und neben der Schulter, wenn der Auftrag keine Stelle nennt
RAND = 0.02                     # m: So weit bleibt sein Rand von der Kante weg
RUNDUM = 0.010                  # m um ihn herum muss die Platte zu sehen sein, mindestens GENUG davon
GENUG = 0.90
STUFE = 0.005                   # m: Liegt ein Viertel seines Standplatzes so viel höher als ein anderes, liegt dort etwas Flaches, etwa ein Handy
RASTER = 0.03                   # m zwischen zwei Stellen
HOCH = 0.04                     # m, so hoch hält er ihn über dem Platz, bevor er gerade hinuntergeht
BLICKE, AUFGEBEN = 12, 10       # öfter sieht er nicht hin, meist reichen drei bis fünf. Und so viele Stellen, die kein Blick zeigt
# Hält er fast waagrecht, geht jeder Blick flach nach vorn, und der Gegenstand steht im Weg: Er braucht 7 bis 14. Nach 12 gab er in einem
# von vier Fällen auf, obwohl der Tisch leer war (Fahrt „holen“ auf GitHub, 01.01.2027).
WAAGRECHT, BLICKE_WAAGRECHT = math.radians(10), 20
STELLEN, NACHSCHUB = 12, 4      # so viele mögliche Stellen vergleicht er: Welcher fehlt am wenigsten? Und so viele später noch
# So viele Haltungen würfelt er auf einmal, bis GEHEN davon nirgends anstoßen, höchstens RUNDEN Mal: Neben einer Wand ist das nur jede
# zehnte. Von den besten freien schätzt er GENAU genauer und versucht VERSUCHE anzufahren.
VORRAT, GEHEN, RUNDEN, IM_BILD, GENAU, VERSUCHE = 60000, 5000, 4, 1500, 100, 4
PROBEN = 300                    # Zellen zum Schätzen
ANLAEUFE, WEGE = 3, 12          # so viele Wege legt er für eine freie Stelle zur Prüfung vor, und so viele rechnet er dafür höchstens fertig
FAST, DICHTER = 500, 4          # Fehlt auf dem Weg weniger als das (Punkte), sucht er so oft daneben, bevor er noch einmal hinsieht
AM_PLATZ = 2.0                  # so viel wichtiger ist, was am Platz selbst noch fehlt, als was auf dem Weg dorthin fehlt
WENIG = 0.03                    # ein Blick, der weniger vom Fehlenden zeigt, lohnt nicht
JE_RAD = 0.05                   # so viel mehr muss ein Blick zeigen, wenn sich ein Gelenk dafür 1 rad weiter dreht
BILDER = 3                      # aus so vielen Bildern mittelt der Arm eines (ablauf.Looker.pictures)
UEBER = 0.05                    # m: So hoch über der Fläche ist die Kamera mindestens
HOEHE = 0.015                   # m um die gemessene Höhe liegen Punkte der Platte
BESETZT = 'dort steht etwas, oder die Platte ist zu Ende'


@dataclass
class Stelle:
    """Eine Stelle, an der er stehen könnte, und wie der Arm dorthin kommt."""
    ort: tuple                  # (x, y)
    griff: griff.Grasp          # position: der Greifpunkt, wenn er steht, lift: darüber, pre: dorthin geht die leere Hand zurück
    haltungen: list             # Winkel dazu, von pre über position bis lift, wie erreichbar.Pruefer.strecken
    masken: tuple = None        # der Raum am Platz selbst, siehe umsehen.Umsicht.raum
    knoten: int = None          # Nummer von darueber im Wegenetz
    abgelehnt: int = 0          # so viele Wege dorthin hat schon jemand abgelehnt
    gerechnet: int = 0          # so viele hat er schon fertig gerechnet

    @property
    def darueber(self):
        return np.asarray(self.haltungen[-1])


@dataclass
class Platz:
    """Was bei der Suche herauskam. Ohne stelle sagt grund, woran es lag."""
    grund: str = ''
    stelle: Stelle = None
    weg: np.ndarray = None      # Winkel von dort, wo der Arm steht, bis über den Platz, der Gegenstand senkrecht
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

    def __init__(self, umsicht, scene, leer, eigenes_bild, zufall):
        """leer: aufrecht.Raum ohne Karte, nur mit Roboter und Fläche."""
        self.umsicht, self.world, self.bild = umsicht, umsicht.world, eigenes_bild
        arm, self.q = self.world.arm, np.zeros((0, 6))
        for _ in range(RUNDEN):
            q4 = arm.lower[:4] + zufall.random((VORRAT, 4)) * (arm.upper[:4] - arm.lower[:4])
            q = aufrecht.mit_hand(arm, q4, leer.ding.neigung, math.pi / 2)
            q = q[np.isfinite(q).all(axis=1)]
            lagen = arm.links(q)[-1] @ arm.camera_nominal
            q = q[(lagen[:, 2, 3] > scene.table_top_z + UEBER) & (lagen[:, 2, 2] < 0.2)]
            self.q = np.vstack([self.q, q[leer.frei(q, nur_grob=True)]])
            if len(self.q) >= GEHEN:
                break
        self.lagen = arm.links(self.q)[-1] @ arm.camera_nominal
        grob = eigenes_bild[BLOCK // 2::BLOCK, BLOCK // 2::BLOCK] < 1.0
        self._davor = ndimage.binary_dilation(grob, np.ones((3, 3)))
        self.schon, self.vergeblich = set(), set()              # von dort sah er schon hin, und dorthin kam er seit dem letzten Bild nicht
        self.platte_bis = 0.95 * karten.Karte.platte_bis(self.world.camera, BILDER)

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
        gesucht = [(b, wert) for b, wert in ((Bedarf(karte, maske, self.umsicht.im_weg), wert) for maske, wert in gesucht) if b.offen]
        if not gesucht:
            return []
        summe, nummern = sum(wert for _, wert in gesucht), np.setdiff1d(np.arange(len(self.q)), list(self.schon | self.vergeblich))
        weg = JE_RAD * np.abs(self.q[nummern] - von).max(axis=1)
        zeigt = np.zeros(len(nummern))
        for bedarf, wert in gesucht:
            proben = np.linspace(0, len(bedarf.zellen) - 1, min(PROBEN, len(bedarf.zellen))).astype(int)
            zeigt += wert / summe * self._schaetzen(bedarf.zellen[proben], bedarf.niedrig[proben], nummern)
        folge = np.argsort(weg - zeigt, kind='stable')
        folge, frei = nummern[folge][zeigt[folge] > WENIG], []
        for ab in range(0, len(folge), IM_BILD):
            teil = folge[ab:ab + IM_BILD]
            frei.extend(teil[raum.frei(self.q[teil], nur_grob=True)])
            if len(frei) >= GENAU:
                break
        nummern = np.array(frei[:GENAU], int)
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

    def __init__(self, umsicht, scene, ding, haut, start, huelle=None, karte=None, zufall=None, atem=lambda: None):
        """start: Winkel, in denen der Arm jetzt steht. haut: pruefung.held_surface. karte: was er von hier schon gesehen hat.

        atem: wird beim Rechnen alle ein bis zwei Sekunden gerufen, damit ein Abbruch nicht warten muss.
        """
        self.umsicht, self.world, self.scene, self.ding, self.atem = umsicht, umsicht.world, scene, ding, atem
        self.haut = np.asarray(haut, float)
        self.huelle, self.zufall = huelle or aufrecht.Huelle(self.world.geometry), zufall or np.random.default_rng()
        self.karte = karte or karten.Karte(scene)
        self.punkte = []                                        # je Bild (Entfernung, Punkte der Platte), das nächste zuerst
        self.fest = aufrecht.Abstandsfeld(scene.obstacles)
        leer = self._raum(scene)
        self.blicke = Blicke(umsicht, scene, leer, bild_davon(self.world, self.haut), self.zufall)
        self.netz = aufrecht.Wegenetz(leer, self.karte, start, self.zufall, atem)
        self.hier = self.netz.start

    # ---- Stellen -----------------------------------------------------------------------------------------------------

    def _raum(self, scene):
        return aufrecht.Raum(self.world, scene, self.ding, self.haut, self.huelle, fest=self.fest)

    @property
    def mit_karte(self):
        return replace(self.scene, obstacles=self.scene.obstacles + (self.karte,))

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
        vor = erreichbar.HERAN + 1
        if self.netz.trifft(stelle.haltungen[vor - 1:]) or self.netz.trifft(stelle.haltungen[:vor], mit_ding=False):
            return BESETZT                                      # auf einer vollen Fläche sind das die meisten, und genau dauert lange
        grund = self.umsicht.pruefer.stoesst(self.scene, stelle.haltungen, self._koerper(stelle))
        if grund:
            return grund
        # Jede Zelle, durch die er beim Absetzen kommt, muss gesehen sein, sonst hält die Prüfung vor dem Fahren den Arm über dem Platz an.
        # Darum alle Punkte seiner Oberfläche und kleine Schritte: Mit weniger fehlten 5 bis 150 Zellen, nach denen niemand sah.
        hinunter = fill_in(stelle.haltungen[vor - 1:], 0.5)
        stelle.masken = self.umsicht.raum(self.karte, ((hinunter, self.haut), (stelle.haltungen[:vor], None)))
        if stelle.masken is None:
            return 'der Platz liegt am Rand dessen, was er überblickt'
        stelle.knoten = int(self.netz.dazu(stelle.darueber)[0])
        return ''

    def erreicht(self, orte):
        """Zu welchen dieser Stellen (x, y) käme er, wenn nur da ist, was jemand gesehen hat? Zum Rechnen, nicht zum Fahren."""
        gehen = []
        self.netz.neues_bild(self._raum(self.mit_karte))
        alle, _ = self.kandidaten(orte)
        for ort in orte:
            wege = (s for s in alle if s.ort == ort and not self._einrichten(s))
            if any(self.netz.weg(self.hier, [s.knoten]) is not None for s in wege):
                gehen.append(ort)
        return gehen

    def _fehlt(self, stelle):
        """Maske der Zellen am Platz, die er noch sehen muss, None, wenn dort etwas steht oder keine Platte ist."""
        frei, gesehen, _ = stelle.masken
        if (frei & (self.karte.zustand == karten.BELEGT)).any():
            return None
        fehlt = gesehen & (self.karte.zustand == karten.UNBEKANNT)
        fuss = self._fuss(stelle)
        if not fehlt.any() and (self.karte.platte[fuss].mean() < GENUG or not self._eben(stelle)):
            return None                                         # alles frei gesehen, aber keine Platte darunter, oder er stünde schief
        return fehlt

    def _eben(self, stelle):
        """Liegt unter ihm nichts Flaches? Die Karte übersieht aus der Ferne alles, was niedriger ist als karte.FLACH, halb darauf kippte er.

        Verglichen werden die Viertel seines Standplatzes, gemittelt über die nächsten Bilder: Ein Viertel misst die Kamera aus 35 cm auf 1 mm.
        Liegt er ganz auf etwas, etwa auf einem Tischset, sind sie gleich hoch.
        """
        viertel = []
        for _, p in self.punkte:
            x, y = (p[:, :2] - stelle.ort).T
            wo = np.where(np.hypot(x, y) < self.ding.radius + RUNDUM, 2 * (x > 0) + (y > 0), -1)
            if min(np.sum(wo == k) for k in range(4)) >= 40:
                viertel.append([np.median(p[wo == k, 2]) for k in range(4)])
            if len(viertel) == 3:
                break
        return not viertel or np.ptp(np.mean(viertel, axis=0)) < STUFE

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

        fahren(weg, scene): fährt den Arm genau diesen Weg, (n, 6), True, wenn er da ist. aufnehmen(): wie bei umsehen.erkunden.
        planen(platz): prüft den Weg über den Platz (platz.bahn) und plant den Rest, bevor sich etwas über die Fläche bewegt. Geht
        das nicht, sucht er weiter. bericht(text): sagt nach jedem Blick, was noch fehlt.
        """
        out = Platz(karte=self.karte)
        offen, gruende = self.kandidaten(stellen(self.scene, self.ding, wunsch, umkreis))
        im_rennen, bestaetigt, raum, ohne_blick = [], False, None, 0
        hoechstens = BLICKE if self.ding.neigung > WAAGRECHT else BLICKE_WAAGRECHT
        while True:
            if raum is None:
                raum = self._raum(self.mit_karte)
                self.netz.neues_bild(raum)
            fehlt = {id(s): self._fehlt(s) for s in im_rennen}
            gruende[BESETZT] += sum(f is None for f in fehlt.values())
            im_rennen = [s for s in im_rennen if fehlt[id(s)] is not None]
            while offen and len(im_rennen) < (STELLEN if out.blicke == 0 else NACHSCHUB):
                self.atem()
                s = offen.pop(0)
                grund = self._einrichten(s)
                if not grund:
                    fehlt[id(s)] = self._fehlt(s)
                    grund = BESETZT if fehlt[id(s)] is None else ''
                if grund:
                    gruende[grund] += 1
                else:
                    im_rennen.append(s)
            out.erreichbar |= bool(im_rennen)
            if not im_rennen:
                out.grund = out.grund or f'keine Stelle: {dict(gruende.most_common(3))}'
                return out
            self.atem()
            zellen = np.array([int(fehlt[id(s)].sum()) for s in im_rennen])
            for _ in range(DICHTER):
                bestes = self.netz.weg(self.hier, [s.knoten for s in im_rennen], AM_PLATZ * zellen)
                if bestes is None or not 0 < bestes[2] < FAST:
                    break
                self.netz.verdichten(bestes[1])
            if bestes is None:
                gruende['kein Weg dorthin'] += len(im_rennen)
                im_rennen = []
                continue
            s, (_, kette, unterwegs) = im_rennen[bestes[0]], bestes
            if not zellen[bestes[0]] and not unterwegs:
                out.weg, out.bahn = self.netz.fertig(kette), None
                s.gerechnet += 1
                if out.weg is None and s.gerechnet < WEGE:      # irgendwo darauf ist es zu eng, das Netz weiß es jetzt
                    continue
                if out.weg is not None:
                    out.stelle, out.hoehe = s, self.hoehe(s)
                    out.fuer_moveit = self.umsicht.fuer_moveit(self.karte, ((out.weg, self.haut),), s.masken[2])
                    if planen(out):
                        out.grund = ''
                        return out
                    out.stelle, out.grund = None, 'kein Weg zu einer freien Stelle'
                s.abgelehnt += 1
                if out.bahn is not None or s.abgelehnt == ANLAEUFE:     # nicht der Weg dorthin, das Absetzen selbst geht nicht
                    im_rennen.remove(s)
                else:
                    self.netz.sperren(*kette[-2:])
                continue
            out.unbekannt.append(int(zellen[bestes[0]]))
            bericht(f'nach {out.blicke} Blicken {len(im_rennen)} Stellen, es fehlen {out.unbekannt[-1]} Zellen dort, {unterwegs} Punkte unterwegs')
            if out.blicke == hoechstens:
                out.grund = out.grund or f'nach {hoechstens} Blicken fehlen für die beste Stelle noch {out.unbekannt[-1]} Zellen'
                return out
            if self._hinfahren(fahren, raum, fehlt[id(s)], kette):
                bestaetigt, raum, ohne_blick = self._ansehen(aufnehmen, bestaetigt), None, 0
                out.blicke += 1
            else:                                               # diese Stelle ist nicht einzusehen, eine andere vielleicht
                out.grund, ohne_blick = 'kein Blick zeigt, was für eine Stelle noch fehlt', ohne_blick + 1
                im_rennen.remove(s)
                if ohne_blick == AUFGEBEN:
                    return out

    def heimweg(self, von, steht=None):
        """Durch gesehenen Raum zurück in die Haltung, in der die Suche begann, senkrecht: Winkel (n, 6), oder None.

        von: wo der Arm jetzt steht. steht: was er gerade abgestellt hat (szene-Körper), die Hand ist dann leer.
        """
        scene, ding, haut = self.mit_karte, self.ding, self.haut
        if steht is not None:
            scene = replace(scene, obstacles=scene.obstacles + (steht,))
            ding, haut = aufrecht.Ding(0.001, 0.002, 0.001, ding.neigung), np.zeros((1, 3))
        self.netz.neues_bild(aufrecht.Raum(self.world, scene, ding, haut, self.huelle))
        hier = int(self.netz.dazu(von)[0])
        for _ in range(2 * DICHTER):
            bestes = self.netz.weg(hier, [self.netz.start])
            if bestes is None:
                break
            weg = self.netz.fertig(bestes[1]) if not bestes[2] else None
            if weg is not None:
                return weg
            self.netz.verdichten(bestes[1])
        return None

    def _hinfahren(self, fahren, raum, am_platz, kette):
        """Dorthin, von wo aus am meisten vom Fehlenden zu sehen ist, am Platz und auf dem Weg dorthin. False: Es gibt nichts."""
        gesucht = (am_platz, AM_PLATZ), (self.netz.ungesehen(kette), 1.0)
        raum.anpassen()
        blicke = self.blicke.beste(self.karte, raum, gesucht, self.netz.q[self.hier])
        ziele = dict(zip(self.netz.dazu(*self.blicke.q[blicke]).tolist(), blicke)) if blicke else {}        # Nummer im Netz und im Vorrat
        for _ in range(WEGE):
            self.atem()
            bestes = self.netz.weg(self.hier, list(ziele), gesehen=True) if ziele else None
            if bestes is None:
                break
            weg = self.netz.fertig(bestes[1])
            if weg is None:                                     # irgendwo darauf ist es zu eng, das Netz weiß es jetzt
                continue
            ziel = bestes[1][-1]
            blick = ziele.pop(ziel)
            if fahren(weg, self.mit_karte):
                self.hier = ziel
                self.blicke.schon.add(blick)
                self.blicke.vergeblich.clear()
                return True
            self.blicke.vergeblich.add(blick)
        self.blicke.vergeblich.update(ziele.values())
        return False

    def _ansehen(self, aufnehmen, bestaetigt):
        """Ein Bild eintragen. bestaetigt: Hat er die Fläche schon in der gemessenen Höhe gesehen?"""
        lage, tiefe, bilder, eigenes = aufnehmen()
        world = self.world
        zur_hand = np.linalg.inv(lage @ np.linalg.inv(world.arm.camera_nominal) @ world.arm.grasp)

        def meins(p):
            return eigenes(p) | self.ding.innen(p @ zur_hand[:3, :3].T + zur_hand[:3, 3], 0.008)
        gesehen = world.camera.points(tiefe) @ lage[:3, :3].T + lage[:3, 3]
        gesehen = gesehen[~meins(gesehen)]
        ebene = messen.table_plane(gesehen, self.scene.table_top_z, sure=bestaetigt)
        if ebene is not None:
            n, abstand = ebene
            mitte = np.array([self.scene.table_front_x + AM_LIEBSTEN[0], AM_LIEBSTEN[1]])
            flaeche.kamera_stimmt(self.scene, (abstand - n[:2] @ mitte) / n[2])
            bestaetigt = True
        self.karte.sehen(world.camera, lage, tiefe, bilder, meins, ebene)
        platte = gesehen[np.abs(gesehen[:, 2] - self.scene.table_top_z) < HOEHE]
        weit = float(np.median(np.linalg.norm(platte - lage[:3, 3], axis=1))) if len(platte) else np.inf
        self.punkte = sorted(self.punkte + [(weit, platte)], key=lambda bild: bild[0])      # aus der Nähe misst sie genauer
        return bestaetigt
