"""Körpermodell eines Roboters für die Armplanung, Format 1 (contracts/koerpermodell.md). Ohne ROS.

Das Roboter-Repo liefert die Datei: Quader im Roboterrahmen (x vorn, y links, z oben, Ursprung am Boden unter
der Robotermitte), die Lage der Arm-Füße bei Hub ganz oben und den Hubweg. Hier wird daraus die Liste der
Hindernisse im Rahmen eines Arms. Eine fehlerhafte Datei wird abgelehnt, nie stillschweigend ersetzt.
"""
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

FORMAT = 1
TOP_KEYS = {'format', 'roboter', 'arme', 'hubweg', 'koerper'}
ARM_KEYS = {'fuss', 'gespiegelt'}
TEIL_KEYS = {'name', 'von', 'bis', 'mit_hub', 'gehoert_zu'}


@dataclass(frozen=True)
class Arm:
    name: str
    fuss: tuple             # arm_base_link im Roboterrahmen bei Hub ganz oben, m
    gespiegelt: bool        # Spiegelbild des Arms im Arm-Repo: dann wird y gespiegelt


@dataclass(frozen=True)
class Teil:
    name: str
    von: tuple              # kleinste Ecke im Roboterrahmen, m
    bis: tuple              # größte Ecke
    mit_hub: bool           # fährt mit dem Hub, etwa ein anderer Arm
    gehoert_zu: str         # Arm, zu dem das Teil gehört, oder ''


@dataclass(frozen=True)
class Koerpermodell:
    roboter: str
    arme: dict
    hubweg: float
    teile: tuple
    quelle: str

    def arm(self, name):
        if name not in self.arme:
            raise ValueError(f'{self.quelle}: kein Arm {name!r}, nur {", ".join(sorted(self.arme))}')
        return self.arme[name]

    def fuss(self, arm='rechts', hub=0.0):
        """Lage von arm_base_link im Roboterrahmen, wenn der Hub um hub abgesenkt ist."""
        if not -1e-9 <= hub <= self.hubweg + 1e-9:
            raise ValueError(f'{self.quelle}: Hub {hub} m liegt außerhalb von 0 bis {self.hubweg} m')
        return np.array(self.arm(arm).fuss, float) - [0.0, 0.0, hub]

    def in_arm(self, punkte, arm='rechts', hub=0.0):
        """Punkte aus dem Roboterrahmen in den Rahmen des Arms."""
        p = np.atleast_2d(np.asarray(punkte, float)) - self.fuss(arm, hub)
        return p * [1, -1, 1] if self.arm(arm).gespiegelt else p

    def hindernisse(self, arm='rechts', hub=0.0):
        """Quader im Rahmen des Arms als (Name, Mitte, Größe). Teile des Arms selbst fehlen."""
        out = []
        for t in self.teile:
            if t.gehoert_zu == arm:
                continue
            senkung = [0.0, 0.0, hub if t.mit_hub else 0.0]
            ecken = self.in_arm([np.subtract(t.von, senkung), np.subtract(t.bis, senkung)], arm, hub)
            lo, hi = ecken.min(0), ecken.max(0)
            out.append(('koerper_' + t.name, tuple(float(v) for v in (lo + hi) / 2), tuple(float(v) for v in hi - lo)))
        return out


def _zahlen(wert, wo, n=3):
    if not isinstance(wert, (list, tuple)) or len(wert) != n:
        raise ValueError(f'{wo}: {n} Zahlen erwartet, bekam {wert!r}')
    out = []
    for v in wert:
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
            raise ValueError(f'{wo}: keine endliche Zahl: {v!r}')
        out.append(float(v))
    return tuple(out)


def _schluessel(eintrag, erlaubt, wo):
    if not isinstance(eintrag, dict):
        raise ValueError(f'{wo}: Zuordnung erwartet')
    fremd = set(eintrag) - erlaubt
    if fremd:
        raise ValueError(f'{wo}: unbekannte Schlüssel {", ".join(sorted(fremd))}')


def parse(raw, quelle='?'):
    """Körpermodell aus den gelesenen YAML-Daten; prüft jede Angabe."""
    _schluessel(raw, TOP_KEYS, quelle)
    if raw.get('format') != FORMAT:
        raise ValueError(f'{quelle}: format {raw.get("format")!r}, verstanden wird nur {FORMAT}')
    roboter = raw.get('roboter')
    if not isinstance(roboter, str) or not roboter.strip():
        raise ValueError(f'{quelle}: roboter fehlt')
    if not isinstance(raw.get('arme'), dict) or not raw['arme']:
        raise ValueError(f'{quelle}: arme fehlt')
    arme = {}
    for name, a in raw['arme'].items():
        wo = f'{quelle}: Arm {name}'
        _schluessel(a, ARM_KEYS, wo)
        gespiegelt = a.get('gespiegelt', False)
        if not isinstance(gespiegelt, bool):
            raise ValueError(f'{wo}: gespiegelt ist true oder false')
        arme[str(name)] = Arm(str(name), _zahlen(a.get('fuss'), f'{wo}, fuss'), gespiegelt)
    hubweg = raw.get('hubweg')
    if isinstance(hubweg, bool) or not isinstance(hubweg, (int, float)) or not 0.0 <= hubweg < 2.0:
        raise ValueError(f'{quelle}: hubweg ist eine Länge von 0 bis 2 m, bekam {hubweg!r}')
    if not isinstance(raw.get('koerper'), list) or not raw['koerper']:
        raise ValueError(f'{quelle}: koerper fehlt')
    teile, namen = [], set()
    for i, t in enumerate(raw['koerper']):
        wo = f'{quelle}: koerper[{i}]'
        _schluessel(t, TEIL_KEYS, wo)
        name = t.get('name')
        if not isinstance(name, str) or not name or not name.replace('_', '').isalnum():
            raise ValueError(f'{wo}: name aus Buchstaben, Ziffern und _ erwartet, bekam {name!r}')
        if name in namen:
            raise ValueError(f'{wo}: name {name} doppelt')
        namen.add(name)
        von, bis = _zahlen(t.get('von'), f'{wo} {name}, von'), _zahlen(t.get('bis'), f'{wo} {name}, bis')
        if not all(a < b for a, b in zip(von, bis)):
            raise ValueError(f'{wo} {name}: von muss in jeder Achse kleiner sein als bis')
        mit_hub = t.get('mit_hub', False)
        if not isinstance(mit_hub, bool):
            raise ValueError(f'{wo} {name}: mit_hub ist true oder false')
        gehoert_zu = t.get('gehoert_zu', '')
        if gehoert_zu and gehoert_zu not in arme:
            raise ValueError(f'{wo} {name}: gehoert_zu nennt keinen der Arme')
        teile.append(Teil(name, von, bis, mit_hub, gehoert_zu or ''))
    for a in arme.values():
        for t in teile:
            if t.gehoert_zu != a.name and all(lo < p < hi for p, lo, hi in zip(a.fuss, t.von, t.bis)):
                raise ValueError(f'{quelle}: der Fuß von Arm {a.name} liegt in {t.name}')
    return Koerpermodell(roboter.strip(), arme, float(hubweg), tuple(teile), quelle)


def load(path):
    path = Path(path)
    if not path.is_file():
        raise FileNotFoundError(f'Körpermodell fehlt: {path}')
    return parse(yaml.safe_load(path.read_text(encoding='utf-8')), str(path))
