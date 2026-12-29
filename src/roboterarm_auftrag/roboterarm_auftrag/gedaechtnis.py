"""Was der Greifer hält, über einen Neustart des Programms hinweg. Ohne ROS.

Der Greifer behält einen Gegenstand auch dann, wenn alle Programme neu starten. Das Programm des Arms wüsste danach aber nicht
mehr, was es ist, wie es im Greifer steht und wie schwer es ist. Deshalb schreibt es das auf, sobald die Finger schließen, und wirft
den Zettel weg, wenn der Greifer wieder leer ist. Ob der Zettel noch stimmt, sagt der Greifer selbst: Er meldet, ob er etwas hält.
"""
import json
import math
import os
import re
from pathlib import Path

import numpy as np
from roboterarm_planning import szene

FORMAT = 1
ARTEN = {'Cylinder': szene.Cylinder, 'Box': szene.Box}


def standarddatei(name):
    """Je Arm eine eigene Datei. name: der ROS-Name des Knotens mit Namensraum."""
    return Path.home() / '.local/state/roboterarm' / f'gehalten_{re.sub("[^A-Za-z0-9.-]+", "_", name).strip("_")}.json'


class Gedaechtnis:
    def __init__(self, datei=None, melden=lambda text: None):
        """datei: None heißt, er merkt sich nichts, so in der Simulation und in Prüfungen."""
        self.datei, self.melden = datei and Path(datei), melden

    def merken(self, koerper, wo, winkel, **werte):
        """koerper: szene.Cylinder oder Box. werte: Zahlen, Texte und Listen von Zahlen."""
        if self.datei is None:
            return
        inhalt = {'format': FORMAT, 'koerper': [type(koerper).__name__, _einfach(vars(koerper))], 'wo': wo, 'winkel': _einfach(winkel),
                  'werte': _einfach(werte)}
        neu = self.datei.with_suffix('.neu')
        try:
            self.datei.parent.mkdir(parents=True, exist_ok=True)
            with open(neu, 'w', encoding='utf-8') as f:
                json.dump(inhalt, f, ensure_ascii=False)
                f.flush()
                os.fsync(f.fileno())
            os.replace(neu, self.datei)
        except OSError as fehler:
            self.melden(f'Was der Greifer hält, lässt sich nicht in {self.datei} aufschreiben ({fehler}). Nach einem Neustart weiß es '
                        'der Arm dann nicht mehr.')

    def lesen(self):
        """(koerper, wo, winkel, werte) oder None. Die Datei könnte fehlen, beschädigt oder von Hand geändert sein."""
        try:
            inhalt = json.loads(self.datei.read_text(encoding='utf-8')) if self.datei else {}
            if inhalt.get('format') != FORMAT:
                return None
            art, felder = inhalt['koerper']
            koerper = ARTEN[art](**{k: tuple(v) if isinstance(v, list) else v for k, v in felder.items()})
            winkel = np.array(inhalt['winkel'], float)
            zahlen = [v for v in (*winkel, *(w for v in felder.values() for w in (v if isinstance(v, list) else [v]))) if not isinstance(v, str)]
            if winkel.shape != (6,) or not all(math.isfinite(z) for z in zahlen):
                return None
            return koerper, str(inhalt['wo']), winkel, dict(inhalt['werte'])
        except (OSError, ValueError, TypeError, KeyError, AttributeError):
            return None

    def vergessen(self):
        if self.datei is not None:
            try:
                self.datei.unlink(missing_ok=True)
            except OSError as fehler:
                self.melden(f'{self.datei} lässt sich nicht löschen: {fehler}')


def _einfach(wert):
    """Ohne numpy, für JSON."""
    if isinstance(wert, dict):
        return {k: _einfach(v) for k, v in wert.items()}
    if isinstance(wert, (list, tuple, np.ndarray)):
        return [_einfach(v) for v in wert]
    return wert.item() if isinstance(wert, np.generic) else wert
