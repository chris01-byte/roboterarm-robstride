"""Lichttest: Wie dunkel darf es werden, und hilft eine Lampe neben der Kamera? Ohne Zollstock, ohne genaues Ausrichten.

    bash tools/kameratest/start.sh licht

Kamera und Dinge bleiben stehen, nur das Licht ändert sich. Was sie bei hellem Licht misst, gilt als richtig. Bei weniger Licht zählt,
wie viel davon sie noch genauso misst. Hell genug ist es für den Arm, wenn sie die Dinge fast ganz sieht.
"""
import time

import numpy as np

import auswerten
from kamera import FEIN, KeineKamera

BILDER = 4                      # so viele je Messung, daraus wird eines wie am Arm
NAH_GENUG = 0.8                 # m, weiter weg zählt nichts
GLEICH = 0.010, 0.02            # m und Anteil der Entfernung: So nah am Wert bei hellem Licht gilt ein Bildpunkt als richtig
KANTE = 0.015                   # m: Wo die Tiefe von Punkt zu Punkt so springt, vergleicht er nichts
DING = 0.015                    # m über dem Tisch
REICHT = 0.8                    # so viel von den Dingen muss sie sehen
DUNKEL_S = 10.0                 # Zeit, um den Bildschirm abzudunkeln
STUFEN = (
    ('hell', 'Mach es so hell wie möglich: alle Lampen an.', 0.0),
    ('abends', 'Jetzt so, wie es abends bei dir normalerweise ist, zum Beispiel nur eine Lampe.', 0.0),
    ('dunkel', 'Jetzt so dunkel, wie es geht: Licht aus, Rollo zu. Dreh auch den Bildschirm weg oder stell ihn dunkel.', DUNKEL_S),
    ('Taschenlampe', 'Lass es dunkel. Halte die Taschenlampe vom Handy direkt neben die Kamera, sie soll dorthin leuchten, wo die Kamera hinsieht.', DUNKEL_S))
# Voreinstellung der Kamera, Bilder je Sekunde, längste Belichtung in us. Wenn der Arm misst, steht er still und kann länger belichten.
EINSTELLUNGEN = {'streng': ('Close Range High Accuracy', 30, None), 'normal': ('Close Range Default', 30, None), 'lang': ('Close Range Default', 5, 190000)}


class Lichttest:
    def __init__(self, dialog, kamera, sichern=lambda ergebnis: None, bilder=lambda name, tiefe: None, livebild=None):
        self.dialog, self.kamera, self.sichern, self.bilder_sichern, self.livebild = dialog, kamera, sichern, bilder, livebild
        self.bericht, self.bild, self.linse, self.warten = {'stufen': {}}, {}, None, time.sleep

    def lauf(self):
        self.bericht['kamera'] = angaben = self.kamera.angaben()
        da = angaben.get('voreinstellungen') or []
        self.einstellungen = {k: v for k, v in EINSTELLUNGEN.items() if v[0] in da}
        if not self.einstellungen:
            raise KeineKamera(f'Diese Kamera hat keine Einstellung für die Nähe. Sie bietet: {", ".join(da)}')
        self.dialog.sagen(f'\nKamera gefunden: {angaben["name"]}, Firmware {angaben["firmware"]}, angeschlossen über {angaben["anschluss"]}.')
        self.dialog.sagen('\nLichttest, etwa 5 Minuten\nStell etwas Buntes (zum Beispiel eine Dose) und etwas Einfarbiges (zum Beispiel eine weiße Tasse) auf den '
                          'Tisch, eine Handbreit auseinander. Beide sollen ganz im Bild sein und etwa 30 bis 50 cm vor der Kamera stehen. Auf den '
                          'Zentimeter kommt es nicht an. Danach nichts mehr bewegen, nur das Licht.')
        self._ausrichten()
        for name, text, pause in STUFEN:
            self.dialog.weiter(f'\n{text}')
            if pause:
                self.dialog.sagen(f'Du hast {pause:.0f} Sekunden. Es piept, wenn ich fertig bin.')
                self.warten(pause)
            self.dialog.sagen('Ich messe, etwa 15 Sekunden. Bitte nichts bewegen ...')
            self._messen(name)
            self.dialog.sagen('\aFertig.')
            self.bericht['stufen'] = self._auswerten()
            self.sichern(self.bericht)
        return self._zeigen()

    def _ausrichten(self):
        if self.livebild is None:
            return self.dialog.weiter('Bereit?')
        self.livebild.urteil = lambda linse, tiefe: ('Beide Dinge ganz im Bild? Dann im Terminal Enter drücken.', True)
        with self.livebild:
            self.dialog.sagen(f'Im Browser geht jetzt das Livebild der Kamera auf. Wenn nicht, öffne dort diese Adresse: {self.livebild.adresse}')
            self.dialog.weiter('Bereit?')
        if self.livebild.fehler:
            self.dialog.sagen(f'Das Livebild ging nicht ({self.livebild.fehler}). Der Test läuft auch ohne.')

    def _messen(self, stufe):
        self.bericht.setdefault('takt', {})[stufe] = takte = {}
        for name, (voreinstellung, je_s, belichtung) in self.einstellungen.items():
            self.kamera.waehlen(voreinstellung)
            with self.kamera.belichtung(belichtung):
                self.linse, bilder, takte[name] = self.kamera.bilder(FEIN, BILDER, je_s)
            self.bild[stufe, name] = auswerten.mitteln(bilder)
            self.bilder_sichern(f'{stufe}_{name}', self.bild[stufe, name])
        self.bericht['linse'] = vars(self.linse)

    def _auswerten(self):
        """Je Stufe und Einstellung der Anteil, den sie richtig misst: (Dinge, Tisch), gemessen an allem bei hellem Licht."""
        hell = np.array([self.bild['hell', name] for name in self.einstellungen])
        soll = np.nanmedian(np.where((hell > 0).any(axis=0), np.where(hell > 0, hell, np.nan), 0.0), axis=0)
        soll = np.where(soll < NAH_GENUG, soll, 0.0)
        sprung = np.zeros(soll.shape, bool)
        for achse in (0, 1):
            gross = np.abs(np.diff(soll, axis=achse)) > KANTE
            sprung |= np.pad(gross, [(0, 1) if a == achse else (0, 0) for a in (0, 1)]) | np.pad(gross, [(1, 0) if a == achse else (0, 0) for a in (0, 1)])
        tisch = auswerten.tisch_finden(self.linse.punkte(soll))
        if tisch is None:
            return {}
        hoehe = np.full(soll.shape, np.nan)
        hoehe[soll > 0] = tisch.punkte(self.linse.punkte(soll))[:, 2]
        with np.errstate(invalid='ignore'):
            ding, platte = (hoehe > DING) & (hoehe < 0.35) & ~sprung, (np.abs(hoehe) < DING) & ~sprung
        self.bericht['punkte'] = {'dinge': int(ding.sum()), 'tisch': int(platte.sum())}
        aus = {}
        for (stufe, name), bild in self.bild.items():
            richtig = (bild > 0) & (np.abs(bild - soll) < np.maximum(GLEICH[0], GLEICH[1] * soll))
            aus.setdefault(stufe, {})[name] = [round(float(richtig[wo].mean()), 3) if wo.any() else None for wo in (ding, platte)]
        return aus

    def _zeigen(self):
        """True, wenn sie die Dinge in jeder Stufe außer im Dunkeln sieht."""
        self.dialog.sagen('\nErgebnis Lichttest: So viel sieht sie richtig, Dinge und Tisch')
        gut = True
        for stufe, werte in self.bericht['stufen'].items():
            teile = [f'{name} {100 * (d or 0.0):.0f} und {100 * (t or 0.0):.0f} %' for name, (d, t) in werte.items()]
            beste = max(d or 0.0 for d, _ in werte.values())
            gut &= beste >= REICHT or stufe == 'dunkel'
            self.dialog.sagen(f'[{"  ok   " if beste >= REICHT else " zu wenig "}] {stufe}: ' + ', '.join(teile))
        return gut
