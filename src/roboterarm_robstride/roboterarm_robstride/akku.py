"""Wie leer ist der Akku? Aus der Spannung, die die Motoren an ihren Klemmen messen (A4). Ohne ROS.

Ohne Strom fällt der Arm, und ein leerer Akku schaltet ab, ohne zu fragen. Deshalb legt der Wächter den Arm vorher ab. Zwei
Schwellen, sie gehören zum Akku des Roboters und stehen in seiner Startdatei:

  warnung    Der Akku wird leer. Was der Arm angefangen hat, macht er fertig, Neues holt er nicht mehr, und wer ihn erst
             freigeben will, muss vorher laden.
  ablegen    Er ist fast leer. Der Wächter senkt den Arm langsam ab.

Fahren die Räder an, bricht die Spannung kurz ein, bremsen sie, steigt sie. Es zählt deshalb der mittlere Wert aus FENSTER
Sekunden über alle Motoren. Ein einzelner Motor, der falsch misst, ändert daran nichts. Unter dauernder Last liegt die Spannung etwas
unter der des ruhenden Akkus, dann kommt beides etwas früher.

Antwortet niemand, weiß der Wächter nichts und tut hier nichts: Einen Ausfall am Bus behandelt er schon auf seine Weise.
"""
import math
import statistics
import time
from collections import deque

GUT, NIEDRIG, LEER = 'gut', 'niedrig', 'leer'
FENSTER = 10.0              # über so viele Sekunden zählt der mittlere Wert
MINDESTENS, MOTOREN = 6, 3  # so viele Werte von so vielen Motoren braucht er dafür
ERHOLT = 0.5                # V: So weit muss die Spannung über einer Schwelle liegen, bis sie nicht mehr gilt
MOEGLICH = 5.0, 100.0       # V: Was ein Motor außerhalb davon meldet, ist keine Spannung
ERLAUBT = 20.0, 60.0        # V: Dazwischen müssen die Schwellen liegen, für die Motoren sind 24 bis 60 V vorgesehen


def volt(wert):
    return f'{wert:.1f} V'.replace('.', ',')


class Akku:
    def __init__(self, warnung=None, ablegen=None, uhr=time.monotonic):
        """warnung, ablegen: V an den Motoren. Beide 0: Der Arm hängt an einem Netzteil, der Wächter misst nur. None: Niemand hat es
        gesagt, dann gibt er den Arm nicht frei."""
        self.warnung, self.ablegen, self.uhr = warnung, ablegen, uhr
        self.eingestellt = warnung is not None and ablegen is not None
        self.ein = self.eingestellt and not warnung == ablegen == 0.0
        if self.ein and not ERLAUBT[0] <= ablegen < warnung <= ERLAUBT[1]:
            raise ValueError(f'Akku: Es muss {volt(ERLAUBT[0])} <= ablegen < warnung <= {volt(ERLAUBT[1])} gelten, oder beides 0 an '
                             f'einem Netzteil. Eingestellt sind {volt(warnung)} und {volt(ablegen)}.')
        self._werte = deque()                   # (Zeit, Motor, V)
        self._stufe = None

    def messung(self, motor, wert):
        """Ein Motor meldet seine Spannung."""
        if math.isfinite(wert) and MOEGLICH[0] <= wert <= MOEGLICH[1]:
            self._werte.append((self.uhr(), motor, wert))

    @property
    def wert(self):
        """Der mittlere Wert der letzten Sekunden, V. None: noch zu wenig oder nichts Neues gemessen."""
        seit = self.uhr() - FENSTER
        while self._werte and self._werte[0][0] < seit:
            self._werte.popleft()
        if len(self._werte) < MINDESTENS or len({m for _, m, _ in self._werte}) < MOTOREN:
            return None
        return statistics.median(v for *_, v in self._werte)

    @property
    def stufe(self):
        """gut, niedrig oder leer. None: nicht gemessen, oder der Arm hängt an einem Netzteil."""
        v = self.wert
        if v is None or not self.ein:
            self._stufe = None
        elif v < self.ablegen + (ERHOLT if self._stufe == LEER else 0.0):
            self._stufe = LEER
        elif v < self.warnung + (ERHOLT if self._stufe in (NIEDRIG, LEER) else 0.0):
            self._stufe = NIEDRIG
        else:
            self._stufe = GUT
        return self._stufe

    def hinweis(self):
        """Was die Person wissen soll, None: nichts."""
        stufe = self.stufe
        if stufe == NIEDRIG:
            return f'Der Akku wird leer: {volt(self.wert)} an den Motoren. Bitte bald laden. Unter {volt(self.ablegen)} legt sich der ' \
                   'Arm von selbst ab.'
        if stufe == LEER:
            return f'Der Akku ist fast leer: {volt(self.wert)} an den Motoren. Bitte laden.'
        return None
