"""Wächter für Freigabebefehle an die Motoren (A4). Ohne ROS.

Der Treiber robstride_ros2 gibt einen Motor, der im Betrieb Run verlässt, von selbst wieder frei
("Run-mode recovery"). Abschalten lässt sich das nicht: Den ersten Freigabebefehl schickt er sofort,
bevor er seine Zeitgrenze prüft. Das widerspricht der Regel, dass nur eine anwesende Person freigibt.

Der Wächter steht deshalb zwischen Treiber und Bus. Alles geht unverändert durch, nur Freigabebefehle
(Typ 3) nicht: Die lässt er nur durch, solange eine Person die Hardware freigibt (das Fenster). Kommt
ein Freigabebefehl außerhalb, kommt er nie am Motor an. Stattdessen hält der Wächter alle Motoren an.
Der Treiber erreicht dann Run nicht wieder, gibt nach seiner Zeitgrenze auf und meldet einen Fehler.
"""
import time
from dataclasses import dataclass

from . import protocol as p


@dataclass(frozen=True)
class Sperre:
    zeit: float         # monotone Uhr, s
    motor: int          # CAN-Nummer des Motors, den der Treiber freigeben wollte


class Waechter:
    def __init__(self, motor_ids, clock=time.monotonic, fenster_max_s=15.0, stopp_pause_s=0.1):
        """motor_ids: alle Motoren am Bus. fenster_max_s: so lange bleibt ein Fenster höchstens offen,
        auch wenn das Schließen ausbleibt. stopp_pause_s: so oft hält der Wächter höchstens alle an."""
        if not motor_ids:
            raise ValueError('ohne Motoren gibt es nichts zu bewachen')
        self.motor_ids = tuple(sorted(set(motor_ids)))
        self.clock = clock
        self.fenster_max_s = fenster_max_s
        self.stopp_pause_s = stopp_pause_s
        self._fenster_bis = None
        self._letzter_stopp = None
        self.durchgelassen = 0
        self.sperren = []

    @property
    def fenster_offen(self):
        return self._fenster_bis is not None and self.clock() < self._fenster_bis

    def oeffnen(self):
        """Eine anwesende Person gibt die Hardware frei: Freigabebefehle dürfen durch."""
        self._fenster_bis = self.clock() + self.fenster_max_s

    def schliessen(self):
        self._fenster_bis = None

    def weiter(self, frame):
        """Was für einen Rahmen des Treibers auf den Bus geht: er selbst, nichts oder Halt an alle."""
        if frame.type != p.TYPE_ENABLE:
            return [frame]
        if self.fenster_offen:
            self.durchgelassen += 1
            return [frame]
        now = self.clock()
        self.sperren.append(Sperre(now, frame.destination))
        if self._letzter_stopp is not None and now - self._letzter_stopp < self.stopp_pause_s:
            return []
        self._letzter_stopp = now
        host = frame.area & 0xFF                     # der Treiber als Absender: die Motoren antworten ihm
        return [p.make_stop(m, host) for m in self.motor_ids]

    def zustand(self):
        letzte = self.sperren[-1] if self.sperren else None
        return {'fenster_offen': self.fenster_offen, 'durchgelassen': self.durchgelassen,
                'gesperrt': len(self.sperren), 'letzte_sperre_motor': letzte.motor if letzte else None}
