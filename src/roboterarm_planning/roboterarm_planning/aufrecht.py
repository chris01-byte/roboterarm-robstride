"""Wege, auf denen der Gegenstand im Greifer senkrecht bleibt. Ohne ROS.

MoveIt dreht auf einer freien Fahrt alle sechs Gelenke gleichmäßig. Eine Tasse kippte dabei auf dem Weg vom Tisch in „Tragen“
um bis zu 63 Grad (29.12.2026). J5 und J6 können das ausgleichen: Zu fast jeder Stellung der ersten vier Gelenke gibt es eine
der letzten beiden, in der er senkrecht steht. Der Weg wird deshalb nur in J1 bis J4 gesucht, und die Hand folgt.

Ein Ergebnis ist noch kein geprüfter Weg. Es geht danach wie jede Bahn von MoveIt durch die unabhängige Prüfung
(ablauf.Looker.near und run), und MoveIt sieht jeden Punkt mit seinen eigenen Körpern nach (planer.Planer.free).
"""
import math
import time
from dataclasses import dataclass

import numpy as np
from scipy.ndimage import map_coordinates

from . import karte, pruefung
from .koerper_pruefen import umriss

# HomeMY fährt mit hängendem Arm, nur die Hand ist nach vorn gebogen (Fahr-Sitzung, 29.12.2026, contracts/gelenke.md). Zeigte
# der Greifer beim Greifen um n nach unten, ist J4 um n / 4 größer: So bleibt die Hand 3 cm vor dem Körper.
FAHREN, JE_NEIGUNG = np.radians([0.0, 0.0, 5.0, 25.0, 90.0, 65.0]), np.array([0.0, 0.0, 0.0, 0.25, 0.0, -1.25])
LUFT = 0.012                    # m um Arm und Gegenstand, etwas mehr, als die Prüfung danach verlangt (ablauf.ABSTAND)
LUFT_HUELLE = 0.002             # m um die gröberen Körper, mit denen MoveIt plant
LUFT_SELBST = 0.010             # m zwischen Gegenstand oder Hand und dem eigenen Arm
BERUEHRT = 0.0005               # m: näher gilt als angestoßen
STEIL = math.sin(math.radians(6.0))     # So weit neben der Senkrechten muss der Unterarm sein, sonst ist J5 unbestimmt
SPRUNG = math.radians(15.0)     # Weiter dreht sich die Hand auf einem Schritt nur, wenn sie umklappt
SCHRITT = math.radians(3.0)     # so dicht wird ein Weg beim Suchen geprüft
WEITE = math.radians(25.0)      # so weit reicht ein Ast beim Suchen
STUFEN = 10                     # so viele Haltungen eines Wegs reichen zum groben Vergleichen (Raum.gerade)
RUNDUNG = math.radians(10.0)    # so weit vor einer Ecke beginnt der Bogen
JE_PUNKT = math.radians(2.0)    # so dicht liegen die Punkte des fertigen Wegs. Dazwischen kippt nichts um mehr als 0,1 Grad
GENAUER = 0.002                 # m: So viel mehr Luft lässt die grobe Suche, dann hält auch der dicht geprüfte Bogen seine LUFT
# Über einer Küchenzeile führt der gerade Weg nach unten durch die Platte. J1 bis J4 aus „Tragen“ als Zwischenhalt, erst zurück und
# dann hinunter, ging in allen 18 gerechneten Fällen von 0,80 bis 0,92 m (29.12.2026).
UEBER = (np.radians([0.0, 0.0, 0.0, 90.0]),)
RASTER, WEIT = 0.010, 0.05      # m: Zellen des Abstandsfelds, und bis zu diesem Abstand rechnet es
VON, BIS = (-0.60, -0.85, -1.20), (0.95, 0.85, 0.65)    # m um die Schulter, weiter reicht der Arm nicht
TEMPO, BESCHLEUNIGUNG = 0.4, 0.8        # rad/s und rad/s², wie JOINT_SCALING mit joint_limits.yaml


def fahrhaltung(neigung=0.0):
    """Winkel, in denen der Roboter mit einem Gegenstand fährt. neigung: So weit zeigte der Greifer beim Greifen nach unten, rad."""
    return FAHREN + neigung * JE_NEIGUNG


def achse(arm, q, neigung):
    """Wohin zeigt, was beim Greifen oben war? (n, 3). Senkrecht ist (0, 0, 1)."""
    g = arm.links(q)[-1] @ arm.grasp
    return g[:, :3, 0] * math.cos(neigung) - g[:, :3, 2] * math.sin(neigung)


def kippt(arm, q, neigung):
    """So weit steht der Gegenstand in diesen Haltungen schief, rad, (n,)."""
    return np.arccos(np.clip(achse(arm, q, neigung)[:, 2], -1.0, 1.0))


def haende(arm, q4, neigung):
    """Zu J1 bis J4 (n, 4) die beiden Stellungen von J5 und J6, in denen der Gegenstand senkrecht steht: (n, 2, 2).

    NaN, wo J5 oder J6 dafür zu weit müsste oder der Unterarm fast senkrecht steht.
    """
    q4 = np.atleast_2d(q4)
    ruhe = arm.links(np.hstack([q4, np.zeros((len(q4), 2))]))[-1] @ arm.grasp
    backen, unterarm = ruhe[:, :3, 1], ruhe[:, :3, 2]           # Bei J5 = J6 = 0 zeigt die Hand den Unterarm entlang
    quer = np.cross([0.0, 0.0, 1.0], unterarm)                  # Die Backenachse muss waagrecht liegen
    laenge = np.linalg.norm(quer, axis=1)
    quer = quer / np.maximum(laenge, 1e-9)[:, None]
    out = np.full((len(q4), 2, 2), np.nan)
    for k, y in enumerate((quer, -quer)):
        j5 = np.arctan2(np.einsum('ij,ij->i', np.cross(backen, y), unterarm), np.einsum('ij,ij->i', backen, y))
        kamera = np.cross(y, unterarm)
        j6 = -np.arctan2(unterarm[:, 2], kamera[:, 2]) - neigung
        j5, j6 = (lo + (w - lo) % (2 * math.pi) for w, lo in zip((j5, j6), arm.lower[4:] - 1e-9))
        geht = (laenge > STEIL) & (j5 <= arm.upper[4] + 1e-9) & (j6 <= arm.upper[5] + 1e-9)
        out[geht, k] = np.stack([j5, j6], axis=1)[geht]
    return out


def mit_hand(arm, q4, neigung, j5):
    """Die sechs Winkel zu J1 bis J4, mit der Hand, deren J5 am nächsten bei j5 liegt. NaN, wo es keine gibt."""
    beide = haende(arm, q4, neigung)
    weg = np.where(np.isfinite(beide[..., 0]), np.abs(beide[..., 0] - np.reshape(j5, (-1, 1))), np.inf)
    return np.hstack([np.atleast_2d(q4), beide[np.arange(len(beide)), weg.argmin(axis=1)]])


@dataclass(frozen=True)
class Ding:
    """Was der Greifer hält, als stehender Zylinder um den Gegenstand herum."""
    radius: float
    hoehe: float
    unten: float                # m vom Boden des Gegenstands bis zum Greifpunkt
    neigung: float = 0.0        # rad: so weit zeigte der Greifer beim Greifen nach unten

    @classmethod
    def aus(cls, koerper, unten, neigung=0.0):
        """koerper: szene.Cylinder oder szene.Box."""
        radius = koerper.radius if hasattr(koerper, 'radius') else math.hypot(*koerper.size[:2]) / 2
        return cls(radius, koerper.height if hasattr(koerper, 'height') else koerper.size[2], unten, neigung)

    def innen(self, p, luft):
        """Welche Punkte im Rahmen arm_grasp_point liegen im Gegenstand oder näher als luft daran?"""
        c, s = math.cos(self.neigung), math.sin(self.neigung)
        hoch, vor = p[..., 0] * c - p[..., 2] * s, p[..., 0] * s + p[..., 2] * c
        return (np.hypot(vor, p[..., 1]) < self.radius + luft) & (hoch > -self.unten - luft) & (hoch < self.hoehe - self.unten + luft)


class Abstandsfeld:
    """Abstand zum nächsten dieser Körper in einem Raster um die Schulter, bis WEIT. Zehntausende Punkte auf einmal.

    basis: ein Feld mit Körpern, die sich nicht ändern. Dann werden nur die neuen gerechnet.
    """

    def __init__(self, koerper, basis=None):
        self.von = np.array(VON)
        form = np.ceil((np.array(BIS) - self.von) / RASTER).astype(int) + 1
        self.feld = np.full(form, WEIT, np.float32) if basis is None else basis.feld.copy()
        for k in koerper:
            hier, abstand = self._abstand(k)
            if hier is not None:
                self.feld[hier] = np.minimum(self.feld[hier], abstand)

    def _abstand(self, koerper):
        """(Ausschnitt des Felds, Abstand zu diesem Körper darin), (None, None), wenn er zu weit weg ist."""
        form = self.feld.shape
        lo, hi = pruefung._bounds(koerper)
        a = np.clip(np.floor((lo - WEIT - self.von) / RASTER).astype(int), 0, form)
        b = np.clip(np.ceil((hi + WEIT - self.von) / RASTER).astype(int) + 1, 0, form)
        if np.any(b <= a):
            return None, None
        hier = tuple(slice(a[k], b[k]) for k in range(3))
        if koerper.name == karte.Karte.name:                    # sie wird nach jedem Bild wieder gefragt
            name = 'feld', *a, *b
            ort = None if koerper.kennt(name) else self._orte(a, b)
            return hier, koerper.distance(ort, name).reshape(b - a)
        return hier, pruefung._distance(self._orte(a, b), koerper).reshape(b - a)

    def _orte(self, a, b):
        """Die Rasterpunkte von a bis b, (n, 3)."""
        return np.stack(np.meshgrid(*(self.von[k] + RASTER * np.arange(a[k], b[k]) for k in range(3)), indexing='ij'), axis=-1).reshape(-1, 3)

    def __call__(self, p):
        """(..., 3) -> (...)"""
        flach = ((p.reshape(-1, 3) - self.von) / RASTER).T
        return map_coordinates(self.feld, flach, order=1, mode='nearest', prefilter=False).reshape(p.shape[:-1])


class Huelle:
    """Punkte auf dem Arm für viele Fragen. Einmal je Programm gerechnet."""

    def __init__(self, geometry):
        def glieder(punkte, raster):
            return {int(link[-1]): pruefung.duenner(p, raster) for link, p in punkte.items() if link != 'arm_base_link'}
        self.fein, self.grob = glieder(geometry.points, 0.007), glieder(umriss(geometry), 0.012)
        self.wenig = {k: p[::max(1, len(p) // 40)] for k, p in self.fein.items()}
        self.koerper = {k: geometry.bodies.get(f'arm_link{k}', []) for k in (1, 2, 3)}


class Raum:
    """Welche Haltungen sind frei, wenn der Arm ding trägt? world: kuenstlich.World, scene: samt Karte."""

    def __init__(self, world, scene, ding, oberflaeche, huelle=None, fuer_moveit=None, luft=LUFT, fest=None):
        """oberflaeche: Punkte auf dem Gegenstand im Rahmen arm_grasp_point (pruefung.held_surface).

        fuer_moveit: die Karte, wie MoveIt sie bekommt, wenn seine Hülle in Ungesehenes ragen darf (umsehen.Wege.fuer_moveit).
        luft: mehr als LUFT, wenn der Arm mit Last weiter durchhängt. fest: Abstandsfeld der Szene ohne Karte, schon gerechnet.
        """
        self.arm, self.ding, self.genug = world.arm, ding, luft
        gesehen = next((b for b in scene.obstacles if b.name == karte.Karte.name), None)
        self.abstand = self.abstand_huelle = fest or Abstandsfeld([b for b in scene.obstacles if b is not gesehen])
        self.sperre = None
        if gesehen is not None:
            # Zu allem, was jemand gesehen oder gemessen hat, zählt der Abstand. Aus Ungesehenem muss der Arm nur wegbleiben, wie
            # auf dem Weg zu einem Griff (ablauf.Looker.air). Beim Suchen bleibt er noch etwas weiter weg.
            fest, belegt = self.abstand, gesehen.nur_belegtes()
            self.abstand, self.abstand_huelle = Abstandsfeld([belegt], fest), Abstandsfeld([fuer_moveit or gesehen], fest)
            self.sperre = gesehen.sperre(), gesehen.sperre(ueber_eck=True)
        self.huelle = huelle or Huelle(world.geometry)
        self.punkte = pruefung.duenner(np.asarray(oberflaeche, float), 0.007)
        self.wenig = self.punkte[::max(1, len(self.punkte) // 60)]
        self.luft, self.weit_weg = (luft, LUFT_HUELLE, LUFT_SELBST), True

    def anpassen(self, *enden):
        """An Anfang oder Ziel ist es manchmal enger. Dann reicht das auch unterwegs. False: Dort stößt schon etwas an."""
        fein, grob, selbst = np.min([self._engste(q[None]) for q in enden], axis=0)
        luft = min(self.genug, fein - BERUEHRT), min(LUFT_HUELLE, grob - BERUEHRT), selbst
        if min(luft) <= 0.0:
            return False
        self.luft = luft
        # Steht er am Anfang oder Ziel selbst schon neben einer ungesehenen Zelle, geht es nur so dicht daran entlang.
        glieder, hand = self._lagen(np.array(enden))
        self.weit_weg = self.sperre is None or not any(self.sperre[1](p).any() for p in (
            _bewegt(hand, self.punkte), *(_bewegt(glieder[k - 1], p) for k, p in self.huelle.fein.items())))
        return True

    def _engste(self, q):
        """Kleinster Abstand in einer Haltung: Arm und Gegenstand, MoveIts Hülle, zum eigenen Arm (in Stufen bis LUFT_SELBST)."""
        glieder, hand = self._lagen(q)
        fein = min(float(self.abstand(_bewegt(glieder[k - 1], p)).min()) for k, p in self.huelle.fein.items())
        fein = min(fein, float(self.abstand(_bewegt(hand, self.punkte)).min()))
        if self.sperre and any(self.sperre[0](p).any() for p in (_bewegt(hand, self.punkte), *(
                _bewegt(glieder[k - 1], p) for k, p in self.huelle.fein.items()))):
            fein = 0.0
        grob = min(float(self.abstand_huelle(_bewegt(glieder[k - 1], p)).min()) for k, p in self.huelle.grob.items())
        selbst = next((l for l in (LUFT_SELBST, 0.005, 0.001) if not self._selbst(glieder, hand, self.huelle.fein, self.punkte, l)[0]), 0.0)
        return fein, grob, selbst

    def _lagen(self, q):
        glieder = self.arm.links(q)
        return glieder, glieder[-1] @ self.arm.grasp

    def _selbst(self, glieder, hand, teile, ding, luft):
        """Kommt der Gegenstand dem Arm oder die Hand dem Oberarm zu nahe? (n,)"""
        stoert = np.zeros(len(hand), bool)
        for k in (1, 2, 3, 4, 5):
            stoert |= self.ding.innen(_bewegt(_umgekehrt(hand) @ glieder[k - 1], teile[k]), luft).any(axis=1)
        for k, koerper in self.huelle.koerper.items():
            p = _bewegt(_umgekehrt(glieder[k - 1]) @ glieder[-1], teile[6])
            for r, t, (art, mass) in koerper:
                x = (p - t) @ r
                if art == 'box':
                    stoert |= np.all(np.abs(x) <= mass / 2 + luft, axis=2).any(axis=1)
                else:
                    stoert |= ((np.hypot(x[..., 0], x[..., 1]) <= mass[0] + luft) & (np.abs(x[..., 2]) <= mass[1] / 2 + luft)).any(axis=1)
        return stoert

    def frei(self, q, mehr=0.0, nur_grob=False):
        """(n, 6) -> (n,). Erst mit wenigen Punkten, dann genau. mehr: so viel mehr Luft, m, außer wo es an den Enden schon eng ist.

        nur_grob: nur mit den wenigen Punkten, zum Aussortieren.
        """
        q = np.atleast_2d(q)
        ok, (luft, luft_huelle, luft_selbst) = np.isfinite(q).all(axis=1), self.luft
        luft += mehr if luft == self.genug else 0.0
        zu = self.sperre[1 if mehr and self.weit_weg else 0] if self.sperre else lambda p: np.zeros(p.shape[:-1], bool)
        stufen = (self.huelle.wenig, self.wenig, {}), (self.huelle.fein, self.punkte, self.huelle.grob)
        for teile, ding, grob in stufen[:1] if nur_grob else stufen:
            for hier in np.array_split(np.flatnonzero(ok), max(1, int(ok.sum()) // 200)):
                if not len(hier):
                    continue
                glieder, hand = self._lagen(q[hier])
                gut = np.ones(len(hier), bool)
                for p in (_bewegt(hand, ding), *(_bewegt(glieder[k - 1], p) for k, p in teile.items())):
                    gut &= ((self.abstand(p) >= luft) & ~zu(p)).all(axis=1)
                for k, p in grob.items():
                    gut &= (self.abstand_huelle(_bewegt(glieder[k - 1], p)) >= luft_huelle).all(axis=1)
                if not (grob and mehr):                         # beim Suchen reichen dafür die wenigen Punkte
                    gut &= ~self._selbst(glieder, hand, teile, ding, luft_selbst)
                ok[hier] = gut
        return ok


    def gerade(self, von, nach, sperre):
        """Von jeder dieser Haltungen (n, 6) gerade in J1 bis J4 nach nach, grob mit wenigen Punkten geprüft: (geht es, wie viel Ungesehenes).

        sperre: karte.Karte.sperre mit allem, was niemand gesehen hat. Gezählt werden die Punkte darin, zum Vergleichen.
        """
        teile = np.linspace(0.0, 1.0, STUFEN)
        q4 = von[:, None, :4] + teile[:, None] * (nach[:4] - von[:, None, :4])
        q = mit_hand(self.arm, q4.reshape(-1, 4), self.ding.neigung, np.repeat(von[:, 4], STUFEN)).reshape(len(von), STUFEN, 6)
        geht = np.isfinite(q).all(axis=(1, 2)) & (np.abs(q[:, -1, 4:] - nach[4:]).max(axis=1) < SPRUNG)
        geht &= np.abs(np.diff(q[..., 4], axis=1)).max(axis=1, initial=0.0, where=np.isfinite(np.diff(q[..., 4], axis=1))) < 3 * SPRUNG
        ungesehen = np.zeros(len(von))
        for hier in np.array_split(np.flatnonzero(geht), max(1, int(geht.sum()) // 40)):
            if not len(hier):
                continue
            glieder, hand = self._lagen(q[hier].reshape(-1, 6))
            gut, zahl = np.ones(len(hier) * STUFEN, bool), np.zeros(len(hier) * STUFEN)
            for p in (_bewegt(hand, self.wenig), *(_bewegt(glieder[k - 1], p) for k, p in self.huelle.wenig.items())):
                gut &= (self.abstand(p) >= self.luft[0]).all(axis=1)
                zahl += sperre(p).sum(axis=1)
            geht[hier] = gut.reshape(-1, STUFEN).all(axis=1)
            ungesehen[hier] = zahl.reshape(-1, STUFEN).sum(axis=1)
        return geht, ungesehen


def _bewegt(lagen, punkte):
    """(n, 4, 4) und (m, 3) -> (n, m, 3)"""
    return punkte @ lagen[:, :3, :3].transpose(0, 2, 1) + lagen[:, None, :3, 3]


def _umgekehrt(lagen):
    out = np.zeros_like(lagen)
    out[:, :3, :3] = lagen[:, :3, :3].transpose(0, 2, 1)
    out[:, :3, 3], out[:, 3, 3] = -np.einsum('nji,nj->ni', lagen[:, :3, :3], lagen[:, :3, 3]), 1.0
    return out


class Wegsuche:
    """Sucht Wege durch einen Raum. zufall: numpy.random.Generator."""

    def __init__(self, raum, zufall=None):
        self.raum, self.arm, self.neigung = raum, raum.arm, raum.ding.neigung
        self.zufall = zufall or np.random.default_rng()

    def strecke(self, a, b, schritt=SCHRITT):
        """Haltungen von a nach b, gerade in J1 bis J4, die Hand folgt. None, wenn sie unterwegs umklappen müsste."""
        n = max(1, int(math.ceil(np.abs(b[:4] - a[:4]).max() / schritt)))
        q4 = a[:4] + np.linspace(0.0, 1.0, n + 1)[:, None] * (b[:4] - a[:4])
        q = mit_hand(self.arm, q4, self.neigung, a[4])
        if np.isfinite(q).all() and np.abs(np.diff(q[:, 4])).max() > SPRUNG:       # zwei Hände sind möglich: die nähere zählt
            for i in range(1, n + 1):
                q[i] = mit_hand(self.arm, q4[i], self.neigung, q[i - 1, 4])[0]
        if not np.isfinite(q).all() or np.abs(np.diff(np.vstack([a, q, b])[:, 4:], axis=0)).max() > SPRUNG:
            return None
        q[0], q[-1] = a, b
        return q

    def geht(self, a, b):
        """strecke(a, b), wenn sie frei ist, sonst None. Zuerst kommt die Mitte dran, dort stößt er am ehesten an."""
        q = self.strecke(a, b)
        if q is None:
            return None
        mitte = np.argsort(np.abs(np.arange(1, len(q)) - len(q) / 2), kind='stable') + 1
        for teil in np.array_split(mitte, max(1, len(mitte) // 8)):
            if not self.raum.frei(q[teil], GENAUER).all():
                return None
        return q

    def suchen(self, start, ziel, sekunden=8.0, ueber=UEBER):
        """Haltungen von start nach ziel, (n, 6), J1 bis J4 je höchstens JE_PUNKT auseinander, oder None.

        Gerade, wenn das geht, sonst über einen Zwischenhalt aus ueber (J1 bis J4), sonst wachsen zwei Bäume aufeinander zu
        (RRT-Connect).
        """
        start, ziel = (np.asarray(q, float) for q in (start, ziel))
        ende = time.monotonic() + sekunden
        if not self.raum.anpassen(start, ziel):
            return None
        for weg in ([start, ziel], *([start, mit_hand(self.arm, q4, self.neigung, start[4])[0], ziel] for q4 in ueber)):
            fertig = self.fertig(weg)
            if fertig is not None:
                return fertig
        while time.monotonic() < ende:
            weg = self._verbinden(start, ziel, ende)
            fertig = None if weg is None else self._rund(self._kuerzen(weg, ende))
            if fertig is not None:
                return fertig
        return None

    def _verbinden(self, start, ziel, ende):
        """Knoten eines Wegs, oder None, wenn die Zeit um ist."""
        baeume, unten, oben = [([start], [-1]), ([ziel], [-1])], self.arm.lower[:4], self.arm.upper[:4]
        while time.monotonic() < ende:
            hier, dort = baeume
            neu = self._waechst(hier, unten + self.zufall.random(4) * (oben - unten))
            if neu is not None:
                knoten = hier[0][neu]
                while True:
                    k = self._naechster(dort, knoten)
                    if np.abs(dort[0][k] - knoten).max() < 1e-9:
                        weg = _zurueck(hier, neu)[::-1] + _zurueck(dort, k)[1:]
                        return weg if weg[0] is start else weg[::-1]
                    if self._waechst(dort, knoten[:4], k, knoten) is None:
                        break
            baeume.reverse()
        return None

    @staticmethod
    def _naechster(baum, q):
        return int(np.abs(np.array(baum[0])[:, :4] - q[:4]).max(axis=1).argmin())

    def _waechst(self, baum, q4, k=None, genau=None):
        """Ein Ast vom nächsten Knoten auf q4 zu. Gibt die Nummer des neuen Knotens zurück. genau: Reicht er bis dorthin, endet er dort."""
        k = self._naechster(baum, q4) if k is None else k
        von = baum[0][k]
        weit = np.abs(q4 - von[:4]).max()
        if weit < 1e-9:
            return None
        nach = genau if genau is not None and weit <= WEITE else mit_hand(
            self.arm, von[:4] + (q4 - von[:4]) * min(1.0, WEITE / weit), self.neigung, von[4])[0]
        if not np.isfinite(nach).all() or not self.raum.frei(nach, GENAUER)[0] or self.geht(von, nach) is None:
            return None
        baum[0].append(nach)
        baum[1].append(k)
        return len(baum[0]) - 1

    def _kuerzen(self, weg, ende, versuche=80):
        """Abkürzungen zwischen zufälligen Stellen des Wegs."""
        for _ in range(versuche):
            if len(weg) < 3 or time.monotonic() > ende:
                break
            dicht = [(k, q) for k in range(len(weg) - 1) for q in self.strecke(weg[k], weg[k + 1])[:-1]] + [(len(weg) - 1, weg[-1])]
            (i, a), (j, b) = (dicht[n] for n in sorted(self.zufall.choice(len(dicht), 2, replace=False)))
            if j > i and self.geht(a, b) is not None:
                neu = weg[:i + 1] + [a, b] + weg[j + 1:]
                weg = [q for k, q in enumerate(neu) if k == 0 or np.abs(q - neu[k - 1]).max() > 1e-9]
        return weg

    def fertig(self, weg):
        """Haltungen entlang dieser Knoten, gerade in J1 bis J4, dicht belegt, wenn alles frei ist, sonst None."""
        return self._rund(weg) if all(self.geht(a, b) is not None for a, b in zip(weg, weg[1:])) else None

    def _rund(self, weg):
        """Der fertige Weg: Ecken abgerundet, soweit Platz ist, dicht belegt."""
        bogen = RUNDUNG
        while True:
            q = self._bogen(weg, bogen)
            if q is not None and (len(weg) == 2 or self.raum.frei(q[1:-1]).all()):
                return q
            if bogen < math.radians(0.5):
                return None
            bogen /= 2

    def _bogen(self, weg, bogen):
        """J1 bis J4 gerade, um jede Ecke ein Bogen, der höchstens bogen davor beginnt."""
        ecken, teile = [np.asarray(q[:4]) for q in weg], []
        vorher = ecken[0]
        for a, ecke, b in zip(ecken, ecken[1:], ecken[2:]):
            v, n = a - ecke, b - ecke
            v, n = (r * min(0.5, bogen / max(np.abs(r).max(), 1e-9)) for r in (v, n))
            teile.append(np.array([vorher, ecke + v]))
            t = np.linspace(0.0, 1.0, max(2, int(math.ceil(np.degrees(np.abs(v).max() + np.abs(n).max())))) + 1)[:, None]
            teile.append(ecke + v * (1 - t) ** 2 + n * t ** 2)
            vorher = ecke + n
        teile.append(np.array([vorher, ecken[-1]]))
        dicht = [ecken[0][None]]
        for teil in teile:
            for a, b in zip(teil[:-1], teil[1:]):
                n = max(1, int(math.ceil(np.abs(b - a).max() / JE_PUNKT - 1e-9)))
                dicht.append(a + np.linspace(0.0, 1.0, n + 1)[1:, None] * (b - a))
        q4 = np.vstack(dicht)
        q4 = q4[np.append(True, np.abs(np.diff(q4, axis=0)).max(axis=1) > 1e-9)]
        q = np.empty((len(q4), 6))
        q[0] = weg[0]
        alle = haende(self.arm, q4, self.neigung)
        for i in range(1, len(q4)):
            weit = np.where(np.isfinite(alle[i, :, 0]), np.abs(alle[i, :, 0] - q[i - 1, 4]), np.inf)
            q[i] = *q4[i], *alle[i, weit.argmin()]
            if not weit.min() <= SPRUNG:
                return None
        q[-1] = weg[-1]
        return q


def _zurueck(baum, k):
    """Die Knoten von k bis zur Wurzel."""
    out = []
    while k >= 0:
        out.append(baum[0][k])
        k = baum[1][k]
    return out


def fahrplan(q, tempo=TEMPO, beschleunigung=BESCHLEUNIGUNG):
    """So schnell wie erlaubt durch diese Haltungen, an beiden Enden in Ruhe: (Zeiten, Geschwindigkeiten, Beschleunigungen).

    An jedem Punkt zählt das Gelenk, das am weitesten muss. Gerechnet wird erst rückwärts, wie schnell der Arm an jedem
    Punkt höchstens sein darf, um vor allem Späteren noch bremsen zu können, dann vorwärts.
    """
    q = np.asarray(q, float)
    if len(q) < 2:
        return np.zeros(len(q)), np.zeros_like(q), np.zeros_like(q)
    s = np.append(0.0, np.cumsum(np.maximum(np.linalg.norm(np.diff(q, axis=0), axis=1), 1e-9)))
    erste = np.gradient(q, s, axis=0, edge_order=1)
    zweite = np.gradient(erste, s, axis=0, edge_order=1)
    schnell = np.min(np.where(np.abs(erste) > 1e-9, (tempo / np.maximum(np.abs(erste), 1e-9)) ** 2, np.inf), axis=1)
    # auch ganz ohne Gas darf die Biegung des Wegs kein Gelenk zu stark beschleunigen
    schnell = np.minimum(schnell, np.min(np.where(np.abs(zweite) > 1e-9, beschleunigung / np.maximum(np.abs(zweite), 1e-9), np.inf), axis=1))
    schnell[0] = schnell[-1] = 0.0

    def gas(i, x):
        """Kleinste und größte Beschleunigung entlang des Wegs, bei der an Punkt i mit Tempo² x kein Gelenk zu viel bekommt."""
        a, b = erste[i], zweite[i] * x
        zaehlt = np.abs(a) > 1e-9
        u = np.sort(np.stack([(-beschleunigung - b[zaehlt]) / a[zaehlt], (beschleunigung - b[zaehlt]) / a[zaehlt]]), axis=0)
        return float(u[0].max()), float(u[1].min())

    x = schnell.copy()
    for i in range(len(q) - 2, -1, -1):                         # so schnell, dass er danach noch bremsen kann
        x[i] = min(x[i], x[i + 1] + 2 * (s[i + 1] - s[i]) * max(-gas(i, x[i])[0], 0.0))
    for i in range(1, len(q)):
        x[i] = min(x[i], x[i - 1] + 2 * (s[i] - s[i - 1]) * max(gas(i - 1, x[i - 1])[1], 0.0))
    v = np.sqrt(np.maximum(x, 0.0))
    zeiten = np.append(0.0, np.cumsum(2 * np.diff(s) / np.maximum(v[1:] + v[:-1], 1e-6)))
    u = np.append(np.diff(x) / (2 * np.diff(s)), 0.0)
    return zeiten, erste * v[:, None], erste * u[:, None] + zweite * x[:, None]
