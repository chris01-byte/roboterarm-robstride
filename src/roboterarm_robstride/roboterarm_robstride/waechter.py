"""Wächter für Freigabebefehle an die Motoren und Grenzen im Motor (A4). Ohne ROS.

Der Treiber robstride_ros2 gibt einen Motor, der im Betrieb Run verlässt, von selbst wieder frei
("Run-mode recovery"). Abschalten lässt sich das nicht: Den ersten Freigabebefehl schickt er sofort,
bevor er seine Zeitgrenze prüft. Das widerspricht der Regel, dass nur eine anwesende Person freigibt.

Der Wächter steht deshalb zwischen Treiber und Bus. Alles geht unverändert durch, nur Freigabebefehle
(Typ 3) nicht: Die lässt er nur durch, solange eine Person die Hardware freigibt (das Fenster). Kommt
ein Freigabebefehl außerhalb, kommt er nie am Motor an. Stattdessen hält der Wächter alle Motoren an.
Der Treiber erreicht dann Run nicht wieder, gibt nach seiner Zeitgrenze auf und meldet einen Fehler.

Dazu:
  Moment       Bevor sich das Fenster öffnet, schreibt der Wächter jedem Motor seine Momentgrenze
               (limit_torque) und liest sie zurück. Fehlt eine Bestätigung, gibt er nicht frei.
  Ohne Moment  Nach einem Hardwarefehler behält der Treiber den alten Sollwinkel und schickt ihn nach der
               nächsten Freigabe sofort wieder, mit dem Moment bis zur Grenze. Der Wächter gibt deshalb ab
               jeder Freigabe alle Sollwerte ohne Moment weiter (Lageverstärkung und Vorsteuerung 0, die
               Dämpfung bleibt), bis der Bahnregler läuft. Der hält beim Einschalten die gemessene Stellung.
               So bleibt der Arm im Zustand „Freigegeben“ hängen, wie es der Vertrag verlangt.
"""
import time
from dataclasses import dataclass

from . import protocol as p


@dataclass(frozen=True)
class Sperre:
    zeit: float                 # monotone Uhr, s
    motor: int                  # CAN-Nummer des Motors, den der Treiber freigeben wollte


def momentgrenzen_rahmen(grenzen, host):
    """Schreib- und Lesebefehl für die Momentgrenze jedes Motors. grenzen: {Motor: Nm am Motor}."""
    out = []
    for motor, wert in sorted(grenzen.items()):
        out += [p.make_write_param(motor, host, p.PARAM_LIMIT_TORQUE, wert),
                p.make_read_param(motor, host, p.PARAM_LIMIT_TORQUE)]
    return out


def unbestaetigt(grenzen, gelesen, toleranz=1e-3):
    """Motoren, deren zurückgelesene Momentgrenze fehlt oder abweicht. gelesen: {Motor: Nm}."""
    return [m for m, wert in sorted(grenzen.items())
            if m not in gelesen or abs(gelesen[m] - wert) > toleranz]


class Waechter:
    def __init__(self, motor_ids, clock=time.monotonic, fenster_max_s=15.0, stopp_pause_s=0.1, profile=None):
        """motor_ids: alle Motoren am Bus. fenster_max_s: so lange bleibt ein Fenster höchstens offen,
        auch wenn das Schließen ausbleibt. stopp_pause_s: so oft hält der Wächter höchstens alle an.
        profile: {Motor: Profil} zum Lesen der Sollwerte; ohne prüft er keine Sollwerte."""
        if not motor_ids:
            raise ValueError('ohne Motoren gibt es nichts zu bewachen')
        self.motor_ids = tuple(sorted(set(motor_ids)))
        self.clock = clock
        self.fenster_max_s = fenster_max_s
        self.stopp_pause_s = stopp_pause_s
        self.profile = profile or {}
        self._fenster_bis = None
        self._letzter_stopp = None
        self.ohne_moment_bis_regler = False     # ab der Freigabe, bis der Bahnregler läuft
        self.durchgelassen = 0
        self.sperren = []
        self.ohne_moment = 0                    # Sollwerte mit Lageverstärkung, die ohne Moment weitergingen
        self.momentgrenzen = None               # zuletzt bestätigt: {Motor: Nm}

    @property
    def fenster_offen(self):
        return self._fenster_bis is not None and self.clock() < self._fenster_bis

    def oeffnen(self):
        """Eine anwesende Person gibt die Hardware frei: Freigabebefehle dürfen durch. Bis der Bahnregler
        läuft, bekommen die Sollwerte kein Moment."""
        self._fenster_bis = self.clock() + self.fenster_max_s
        self.ohne_moment_bis_regler = True

    def schliessen(self):
        self._fenster_bis = None

    def regler_laeuft(self):
        """Der Bahnregler ist eingeschaltet und gibt die gemessene Stellung vor: Sollwerte gehen wieder durch."""
        self.ohne_moment_bis_regler = False

    def weiter(self, frame):
        """Was für einen Rahmen des Treibers auf den Bus geht: er selbst, nichts, Halt an alle oder ein
        Sollwert ohne Moment."""
        if frame.type == p.TYPE_MOTION:
            return [self._sollwert(frame)]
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

    def _sollwert(self, frame):
        profile = self.profile.get(frame.destination)
        if profile is None or not self.ohne_moment_bis_regler:
            return frame
        m = p.decode_motion(frame, profile)
        if m.kp <= 0.0 and abs(m.torque) < 0.01:
            return frame                            # zieht ohnehin nicht (die Null liegt zwischen zwei Stufen)
        self.ohne_moment += 1
        return p.make_motion(frame.destination, profile, m.position, 0.0, 0.0, 0.0, m.kd)

    def zustand(self):
        letzte = self.sperren[-1] if self.sperren else None
        grenzen = None
        if self.momentgrenzen:
            grenzen = {str(m): round(v, 3) for m, v in sorted(self.momentgrenzen.items())}
        return {'fenster_offen': self.fenster_offen, 'durchgelassen': self.durchgelassen,
                'gesperrt': len(self.sperren), 'letzte_sperre_motor': letzte.motor if letzte else None,
                'ohne_moment_bis_regler': self.ohne_moment_bis_regler, 'ohne_moment': self.ohne_moment,
                'momentgrenzen': grenzen}
