"""Auf welchem Weg ist rund um den Arm Luft? Danach meldet der Wächter arm/frei (contracts/frei.md). Ohne ROS.

Fällt der Rechner aus, darf die Stromplatine einem freien Arm den Strom lassen: Seine Motoren halten dann von selbst, statt ihn
fallen zu lassen. Drückt er gerade gegen etwas, drückte er weiter, und niemand könnte ihn mehr anhalten. Ein toter Rechner kann
das nicht mehr sagen, also sagt es der Wächter vorher, laufend.

Tisch und Schrank kennt er nicht. Das Programm, das den Arm fährt, nennt ihm vor jeder Fahrt den geprüften Weg, und frei ist der
Arm nur, solange seine Sollwerte darauf liegen. Verlassen sie ihn, gilt er nicht mehr, auch wenn sie später zurückkommen: Der Arm
könnte inzwischen etwas gegriffen haben. So bleibt die Meldung richtig, wenn ein Programm abstürzt oder das Abmelden vergisst.
"""
import json
import math

NEBEN = math.radians(1.0)       # so weit darf ein Sollwert neben dem Weg liegen, rad je Gelenk


class FreierWeg:
    def __init__(self):
        self.gesagt = False             # hat schon ein Programm etwas über den Weg gesagt?
        self.setzen([])

    def setzen(self, punkte, frei_ab=0):
        """punkte: Gelenkwinkel entlang des Wegs, rad, leer: nirgends ist Luft. Bis zum Punkt frei_ab ist noch keine."""
        self.punkte, self.frei_ab, self._bei = [tuple(float(v) for v in q) for q in punkte], frei_ab, 0

    def lesen(self, text, gelenke):
        """Den Weg aus einer Nachricht übernehmen (arm/freier_weg). Was sich nicht lesen lässt, heißt: nirgends ist Luft."""
        try:
            werte = json.loads(text)
            punkte, ab = werte['weg'], int(werte.get('frei_ab', 0))
            gut = ab >= 0 and all(len(q) == gelenke and all(math.isfinite(v) for v in q) for q in punkte)
        except (ValueError, TypeError, KeyError, AttributeError):
            gut = False
        self.setzen(*((punkte, ab) if gut else ([],)))
        self.gesagt = True
        return gut

    def frei(self, q):
        """Steht der Arm mit den Sollwinkeln q auf dem Weg, und ist dort Luft? Hinter sich verbraucht er ihn."""
        ende = len(self.punkte) - 1
        if ende < 0:
            return False
        if _neben(q, self.punkte[ende], self.punkte[ende]) <= NEBEN:
            self._bei = ende
        else:
            self._bei = next((i for i in range(self._bei, ende) if _neben(q, self.punkte[i], self.punkte[i + 1]) <= NEBEN), None)
        if self._bei is None:
            self.setzen([])
            return False
        return self._bei >= self.frei_ab


def _neben(q, a, b):
    """So weit liegt q neben der Strecke von a nach b, rad, das Gelenk mit der größten Abweichung zählt."""
    d = [y - x for x, y in zip(a, b)]
    lang = sum(v * v for v in d)
    t = min(max(sum((p - x) * v for p, x, v in zip(q, a, d)) / lang, 0.0), 1.0) if lang else 0.0
    return max(abs(p - x - t * v) for p, x, v in zip(q, a, d))
