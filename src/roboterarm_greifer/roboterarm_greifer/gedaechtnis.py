"""Wo der Greifer zuletzt in Ruhe stand, über einen Stromausfall und einen Neustart hinweg. Ohne ROS.

Die Spindel hemmt selbst (bestätigt vom Besitzer am 25.12.2026): Ohne Strom steht der Greifer, wo er stand. Der Servo
vergisst dabei nur, die wievielte Umdrehung es war. Seinen Winkel innerhalb einer Umdrehung kennt er weiter. Passt der zur
gemerkten Stellung, gilt die alte Referenz, und die Referenzfahrt entfällt, bei der er ganz öffnen würde.

Gemerkt wird nur in Ruhe, vor jeder Fahrt wird der Zettel weggeworfen: Fällt der Strom mitten in der Fahrt aus, weiß niemand,
wo der Greifer stehen blieb. Hat jemand die Spindel im stromlosen Zustand gedreht oder ist sie gekrochen, passt der Winkel
fast immer nicht mehr. Eine Lücke bleibt: Zufällig passt er bei 2 von 100 Stellungen (TOLERANZ auf beiden Seiten).
"""
import json
import math
import os
import re
from dataclasses import asdict, dataclass
from pathlib import Path

UMDREHUNG = 4096            # Pulse
TOLERANZ = 40               # so weit darf der Winkel danebenliegen, Pulse. 3,5 Grad am Servo, 0,02 mm an der Spindel
FORMAT = 1


@dataclass(frozen=True)
class Zettel:
    richtung: int                   # +1: zunehmende Pulse schließen
    auf: int                        # Encoder am Anschlag AUF
    stellung: int                   # Encoder in Ruhe
    zustand: str                    # GripState
    oeffnung_mm: float = None       # beim Griff, wie Kraft und Strom
    kraft_n: float = None
    strom_ma: float = None

    def brauchbar(self):
        """Stammt er wirklich von hier? Die Datei könnte beschädigt oder von Hand geändert sein."""
        griff = (self.oeffnung_mm, self.kraft_n, self.strom_ma)
        return self.richtung in (-1, 1) and type(self.auf) is int and type(self.stellung) is int and (
            self.zustand in ('idle', 'empty', 'lost') or
            self.zustand == 'grasped' and all(type(w) in (int, float) and math.isfinite(w) for w in griff))

    def auf_jetzt(self, stellung, neu_eingeschaltet):
        """Encoder am Anschlag AUF, wie der Servo heute zählt. None: Er steht nicht mehr, wo er stand.

        neu_eingeschaltet: Der Servo zählt wieder ab null. Sonst muss die Stellung auch in ganzen Umdrehungen stimmen."""
        umdrehungen = round((self.stellung - stellung) / UMDREHUNG)
        if umdrehungen and not neu_eingeschaltet:
            return None
        versatz = umdrehungen * UMDREHUNG
        return self.auf - versatz if abs(self.stellung - stellung - versatz) <= TOLERANZ else None


def standarddatei(geraet):
    """Je Anschluss eine eigene Datei. So verwechselt niemand zwei Arme oder die Simulation mit dem echten Greifer."""
    return Path.home() / '.local/state/roboterarm' / f'greifer_{re.sub("[^A-Za-z0-9.-]+", "_", geraet).strip("_")}.json'


class Gedaechtnis:
    """Der Zettel im Speicher und, wenn es eine Datei gibt, auch dort."""

    def __init__(self, datei=None, melden=None):
        self.datei, self.melden, self.zettel = datei and Path(datei), melden or (lambda text, gut: None), None
        self._datei_weg = False                     # sicher gelöscht. Beim Start weiß das noch niemand

    def lesen(self):
        """Der Zettel aus der Datei. None, wenn es keinen brauchbaren gibt."""
        try:
            inhalt = json.loads(self.datei.read_text(encoding='utf-8')) if self.datei else {}
            zettel = Zettel(**inhalt['zettel']) if inhalt.get('format') == FORMAT else None
        except (OSError, ValueError, TypeError, KeyError, AttributeError):
            zettel = None
        self.zettel = zettel if zettel and zettel.brauchbar() else None
        return self.zettel

    def merken(self, zettel):
        self.zettel, self._datei_weg = zettel, False
        if not self.datei:
            return
        neu = self.datei.with_suffix('.neu')
        try:
            self.datei.parent.mkdir(parents=True, exist_ok=True)
            with open(neu, 'w', encoding='utf-8') as f:
                json.dump({'format': FORMAT, 'zettel': asdict(zettel)}, f)
                f.flush()
                os.fsync(f.fileno())
            os.replace(neu, self.datei)
            self._ordner_sichern()
        except OSError as fehler:
            self._ohne_datei(fehler)

    def vergessen(self):
        """Vor jeder Fahrt. Erst wenn die Datei wirklich weg ist, darf er sich bewegen."""
        self.zettel = None
        if self.datei and not self._datei_weg:
            try:
                if self.datei.exists():
                    self.datei.unlink()
                    self._ordner_sichern()
                self._datei_weg = True
            except OSError as fehler:
                self._ohne_datei(fehler)

    def _ordner_sichern(self):
        ordner = os.open(self.datei.parent, os.O_RDONLY)
        try:
            os.fsync(ordner)
        finally:
            os.close(ordner)

    def _ohne_datei(self, fehler):
        """Ohne verlässliche Datei lieber keine: Nach einem Neustart kommt dann die Referenzfahrt, wie früher."""
        self.melden(f'Die Stellung des Greifers lässt sich nicht in {self.datei} aufschreiben ({fehler}). Nach einem '
                    'Neustart braucht er eine Referenzfahrt.', False)
        try:
            self.datei.unlink(missing_ok=True)
        except OSError:
            pass
        self.datei = None
