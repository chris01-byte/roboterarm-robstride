"""Kameratest für die Handkamera Orbbec Gemini 305 am Stativ (Meilensteine A8 und C2). Es bewegt sich nichts.

    bash tools/kameratest/start.sh
    bash tools/kameratest/start.sh licht       nur wie dunkel es sein darf (licht.py)

Die Kamera sieht schräg von oben auf einen Tisch. Das Programm sagt, was hinzustellen ist, misst es so, wie der Arm es tut, und
vergleicht mit dem Zollstock. Der Bericht und die Tiefenbilder liegen danach in ~/kameratest. Farbbilder speichert es keine.
"""
import math
import os
import sys
import time
import traceback
from pathlib import Path

HIER = Path(__file__).resolve().parent
sys.path[:0] = [str(HIER), str(HIER.parent / 'tischtest'), str(HIER.parents[1] / 'src' / 'roboterarm_nachmessen')]

import numpy as np  # noqa: E402
import yaml  # noqa: E402

import auswerten  # noqa: E402
from dialog import Dialog, ablage, zeigen  # noqa: E402
from kamera import FEIN, GROB, Gemini, KeineKamera  # noqa: E402
from licht import Lichttest  # noqa: E402
from livebild import Livebild  # noqa: E402

EINSTELLUNGEN = HIER.parents[1] / 'src' / 'roboterarm_nachmessen' / 'config' / 'nachmessen.yaml'
BILDER = 12                     # so viele je Messung
NEIGUNG = 40.0, 65.0            # Grad, so weit soll die Kamera nach unten blicken
HOCH = 0.31, 0.42               # m über dem Tisch. So misst sie auch am Arm, aus 20 bis 30 cm bis zur Oberseite
VERSCHOBEN = 1.0, 0.01          # Grad und m: Ab so viel steht die Kamera anders als beim leeren Tisch
DARUEBER = 0.10                 # m, so viel höher als der Gegenstand muss sie stehen, um seine Oberseite zu sehen
GESEHEN = 0.9                   # so viel vom Tisch muss sie richtig messen
GENAU = 10.0                    # mm neben dem Zollstock, aus etwa 45 cm. Der Arm misst aus 18 bis 32 cm, dort sind es 5 (C2)
MASSSTAB = 0.015                # Der Arm verträgt 1 % (nachmessen), der Zollstock ist auf etwa 0,5 % genau
RAUSCHEN = 1.0, 0.2             # mm bei m, damit rechnet die Simulation (nachmessen.yaml)
EBEN = 2.0, 0.25                # mm bei m: Was 6 mm über der Platte liegt, hält der Arm für einen Gegenstand. Er misst aus etwa 25 cm
NAH = 60.0                      # mm, ab hier soll sie messen (A8: die Finger stehen 5 bis 12 cm vor ihr)
NAH_S = 20.0
DINGE = (('dose', 'eine Dose'), ('flasche', 'eine Flasche, höchstens 22 cm hoch'), ('becher', 'einen Becher oder eine Tasse, nicht durchsichtig'),
         ('schachtel', 'eine Schachtel'))
ART = {'flasche': 'dose'}       # so heißt die Form beim Arm: rund und oben zu


def zentimeter(m):
    return f'{100 * m:.0f} cm'


def quadratisch(grenze, abstand):
    """Zwei Augen messen in doppelter Entfernung viermal so ungenau. grenze: (mm, bei m)"""
    return grenze[0] * (abstand / grenze[1]) ** 2


class Kameratest:
    def __init__(self, dialog, kamera, sichern=lambda ergebnis: None, bilder=lambda name, tiefe: None, livebild=None):
        self.dialog, self.kamera, self.sichern, self.bilder_sichern, self.livebild = dialog, kamera, sichern, bilder, livebild
        self.cfg = yaml.safe_load(EINSTELLUNGEN.read_text(encoding='utf-8'))
        self.bericht, self.zeilen, self.modi, self.tisch = {'dinge': []}, [], {}, {}

    def zeile(self, name, text, urteil):
        self.zeilen.append((name, text, urteil))

    def weiter(self, text, urteil):
        """Wartet auf Enter und zeigt so lange das Livebild. urteil(linse, tiefe) -> (Text, passt es?) steht darüber."""
        if self.livebild is None:
            return self.dialog.weiter(text)
        neu, self.livebild.urteil = self.livebild.server is None, urteil
        with self.livebild:
            if neu:
                self.dialog.sagen(f'Im Browser geht jetzt das Livebild der Kamera auf. Wenn nicht, öffne dort diese Adresse: {self.livebild.adresse}')
            self.dialog.weiter(text)
        if self.livebild.fehler:
            self.dialog.sagen(f'Das Livebild ging nicht ({self.livebild.fehler}). Der Test läuft auch ohne.')

    def aufnehmen(self):
        """Je Modus (Linse, Bilder, Takt). fein ist der, den der Arm nehmen soll, die anderen zeigen, ob einer besser wäre."""
        self.dialog.sagen('Ich messe, etwa 10 Sekunden. Bitte nichts bewegen ...')
        aus = {}
        for modus, (voreinstellung, groesse) in self.modi.items():
            self.kamera.waehlen(voreinstellung)
            aus[modus] = self.kamera.bilder(groesse, BILDER)
            self.bericht.setdefault('linsen', {})[modus] = vars(aus[modus][0])
        return aus

    def merken(self, name, aus, umkreis=None):
        """Legt die Tiefenbilder ab, damit sich hinterher alles nachrechnen lässt: das gemittelte und im ersten Modus ein einzelnes."""
        for modus, (linse, bilder, _) in aus.items():
            for zusatz, bild in (('', auswerten.mitteln(bilder[:auswerten.BILDER])), *([('_einzeln', bilder[0])] if modus == 'fein' else [])):
                self.bilder_sichern(f'{name}_{modus}{zusatz}', auswerten.nur_der_tisch(bild, linse, self.tisch[modus], umkreis) if umkreis else bild)

    # ---- die Schritte ------------------------------------------------------------------------------------------------

    def vorstellen(self):
        self.bericht['kamera'] = angaben = self.kamera.angaben()
        self.bericht['werkswerte'] = self.kamera.werkswerte()
        self.dialog.sagen(f'\nKamera gefunden: {angaben["name"]}, Firmware {angaben["firmware"]}, angeschlossen über {angaben["anschluss"]}.')
        if 'USB2' in angaben['anschluss']:
            self.dialog.sagen('Das ist ein langsamer Anschluss. Es geht auch so, besser ist ein USB-3-Kabel direkt am Rechner.')
        anfangs, nah = angaben['voreinstellung'], self.kamera.fuer_die_naehe()
        try:
            self.kamera.waehlen(nah or anfangs)
        except KeineKamera as e:
            self.bericht['naehe_geht_nicht'], nah = str(e), ''
        self.modi = {'fein': (nah or anfangs, FEIN), 'grob': (nah or anfangs, GROB)}
        if nah and nah != anfangs:
            self.modi['fern'] = anfangs, FEIN
        self.bericht['modi'] = {m: [v, f'{g[0]}x{g[1]}'] for m, (v, g) in self.modi.items()}

    def leerer_tisch(self):
        self.dialog.sagen('\n1. Dein Tisch\nMach das Licht an und räum den Tisch vor der Kamera ganz frei, auch ohne Decke. Die Kamera steht etwa 35 cm '
                          'über dem Tisch und blickt schräg nach unten, auf eine Stelle etwa 30 cm vor ihr.')
        hilfen = ['Dein Tisch ist wohl zu glatt für sie: Sie braucht ein Muster. Das ist ein wichtiges Ergebnis, ich merke es mir.\nLeg jetzt eine '
                  'aufgeschlagene Zeitung oder ein Tuch mit Muster glatt dorthin, wo die Kamera hinsieht, und lass sie bis zum Ende liegen.',
                  'Das reicht noch nicht. Bitte mehr Licht machen, oder etwas mit noch mehr Muster hinlegen.']
        while True:
            self.weiter('Bereit?', self._stand)
            aus = self.aufnehmen()
            linse, bilder, takt = aus['fein']
            tisch, werte = auswerten.leerer_tisch(bilder, linse)
            richtig = werte.get('richtig', 0.0)
            hinweis = self._steht_gut(tisch) if richtig > 0.5 else ''
            if not hinweis and richtig > 0.3 and auswerten.wo_steht_etwas(auswerten.mitteln(bilder), linse, tisch, 0.12):
                hinweis = 'Auf dem Tisch steht noch etwas. Bitte wegnehmen, ich messe ihn zuerst leer.'
            if hinweis:
                self.dialog.sagen(hinweis)
                continue
            if 'eigener_tisch' not in self.bericht:             # der erste Versuch zeigt, wie sie den Tisch sieht, wie er ist
                if richtig <= 0.5 and self.dialog.frage(
                        f'Sie erkennt hier nur {100 * richtig:.0f} % einer Tischfläche. Steht sie wie im Bild, ist die Schutzfolie ab und das Licht an? '
                        '(ja oder nein)', ('ja', 'nein')) == 'nein':
                    self.dialog.sagen('Dann ändere das bitte, und noch einmal.')
                    continue
                self.bericht['eigener_tisch'] = werte
                self.zeile('Dein Tisch', f'sie misst {100 * richtig:.0f} % davon richtig', 'gut' if richtig >= GESEHEN else 'schlecht')
                self.merken('eigen', aus)
                self.sichern(self.bericht)
            if richtig >= GESEHEN or not hilfen and richtig > 0.5:
                break                                           # sonst geht es mit dem weiter, was sie sieht
            if not hilfen:
                raise KeineKamera(f'Auch so misst sie nur {100 * richtig:.0f} % der Fläche richtig. Hier hört der Test auf, die Bilder zeigen, woran es liegt.')
            self.dialog.sagen(f'Sie misst nur {100 * richtig:.0f} % der Fläche richtig. {hilfen.pop(0)}')
        self.dialog.sagen(f'Gut: Sie steht {zentimeter(tisch.lage[2, 3])} über dem Tisch und blickt {tisch.neigung:.0f} Grad nach unten.')
        self.bericht['leerer_tisch'] = {}
        for modus, (l, b, t) in aus.items():
            eigener, w = auswerten.leerer_tisch(b, l)
            self.tisch[modus] = eigener or tisch
            self.bericht['leerer_tisch'][modus] = {**w, **t}
        self.merken('leer', aus, 0.6)
        rauschen, eben = quadratisch(RAUSCHEN, tisch.abstand), quadratisch(EBEN, tisch.abstand)
        ist = werte.get('rauschen_mm', math.inf), werte.get('uneben_mm', math.inf)
        self.zeile('Bilder', f'{takt["je_s"]:.0f} je Sekunde', 'gut' if takt['je_s'] > 13 else 'schlecht')
        self.zeile('Rauschen', f'{ist[0]:.1f} mm aus {zentimeter(tisch.abstand)}, erlaubt sind {rauschen:.1f}', 'gut' if ist[0] < rauschen else 'schlecht')
        self.zeile('Ebene', f'{ist[1]:.1f} mm uneben, erlaubt sind {eben:.1f}', 'gut' if ist[1] < eben and richtig >= GESEHEN else 'schlecht')
        self.sichern(self.bericht)

    def _stand(self, linse, tiefe):
        """Was beim Ausrichten über dem Livebild steht: (Text, passt es?)."""
        tisch, werte = auswerten.leerer_tisch(tiefe[None], linse)
        if werte.get('richtig', 0.0) < 0.5:
            return 'Ich erkenne hier keine Tischfläche. Zeigt die Kamera auf den Tisch? Wenn ja: Licht an und im Terminal Enter drücken.', False
        hinweis = self._steht_gut(tisch)
        return hinweis or f'Passt: {zentimeter(tisch.lage[2, 3])} über dem Tisch, Blick {tisch.neigung:.0f} Grad nach unten.', not hinweis

    def _platz(self, linse, tiefe):
        """Dasselbe, während die Person etwas hinstellt."""
        wo = auswerten.wo_steht_etwas(tiefe, linse, self.tisch['grob'])
        if wo is None:
            return 'Stell es dorthin, wo das Kreuz ist.', False
        schieben = self._schieben(wo)
        return schieben or 'Steht richtig. Hände weg, und im Terminal Enter drücken.', not schieben

    @staticmethod
    def _schieben(wo):
        """'' oder wohin es muss. wo: (vor, links) in m von der Bildmitte aus."""
        vor, links = wo
        teile = [f'{abs(100 * v):.0f} cm {a if v > 0 else b}' for v, a, b in ((vor, 'zur Kamera hin', 'von der Kamera weg'),
                                                                           (links, 'nach rechts', 'nach links')) if abs(v) > 0.03]
        return 'Bitte verschieben, von der Kamera aus gesehen: ' + ' und '.join(teile) + '.' if teile else ''

    @staticmethod
    def _steht_gut(tisch):
        """'' oder was zu ändern ist."""
        hoch = tisch.lage[2, 3]
        if tisch.neigung < NEIGUNG[0]:
            return f'Sie blickt zu flach, {tisch.neigung:.0f} Grad. Bitte steiler nach unten, etwa 50 Grad.'
        if tisch.neigung > NEIGUNG[1]:
            return f'Sie blickt zu steil, {tisch.neigung:.0f} Grad. Bitte etwas flacher, etwa 50 Grad.'
        if not HOCH[0] <= hoch <= HOCH[1]:
            return f'Sie steht {zentimeter(hoch)} über dem Tisch. Bitte auf etwa 35 cm stellen.'
        return ''

    def ding(self, name, was):
        """Einen Gegenstand messen und mit dem Zollstock vergleichen. False: Die Person hat keinen."""
        eckig = name == 'schachtel'
        frage = ('schmale Seite, lange Seite und Höhe in mm, zum Beispiel 45 90 120' if eckig else
                 'Breite an der dicksten Stelle (ohne Henkel) und Höhe in mm, zum Beispiel 66 115')
        while True:
            zahlen = self.dialog.zahlen(f'\nNimm {was}, und miss mit dem Zollstock: {frage}. Hast du so etwas nicht, drück nur Enter.', 3 if eckig else 2)
            if not zahlen:
                return False
            if zahlen[-1] / 1000 + DARUEBER <= self.tisch['fein'].lage[2, 3]:
                break
            self.dialog.sagen('Das ist zu hoch für diese Stellung der Kamera. Bitte etwas Niedrigeres nehmen.')
        for versuch in range(4):
            self.weiter('Stell es allein dorthin, wo die Kamera hinsieht, und nimm die Hände weg.', self._platz)
            aus = self.aufnehmen()
            self._tisch_noch_da(aus)
            m = self._messen(aus['fein'], 'fein', name)
            hinweis = '' if m.ok else self._hilfe(aus['fein'], m, versuch)
            if not hinweis:
                break                                           # gemessen, oder es steht richtig und ist trotzdem nicht zu messen
            self.dialog.sagen(hinweis)
        nummer = sum(d['ding'] == name for d in self.bericht['dinge']) + 1
        self.merken(f'{name}{nummer}', aus, 0.25)
        eintrag = {'ding': name, 'zollstock_mm': zahlen, **{modus: self._vergleichen(aus[modus], modus, name) for modus in self.modi}}
        self.bericht['dinge'].append(eintrag)
        text, gut = self._urteil(eintrag['fein'], zahlen, eckig)
        self.zeile(name.capitalize(), text, 'gut' if gut else 'schlecht')
        self.dialog.sagen(f'Gemessen: {text}.' if m.ok else f'Das kann ich nicht messen ({m.reason}). Wahrscheinlich ist es für die Kamera zu glatt und '
                          'einfarbig. Auch das ist ein Ergebnis, weiter geht es.')
        self.sichern(self.bericht)
        return True

    def _tisch_noch_da(self, aus):
        """Sucht den Tisch in jeder Aufnahme neu. Beim ersten Test stand die Kamera am Ende 13 Grad steiler, und nichts passte mehr."""
        alt = self.tisch['fein']
        for modus, (linse, bilder, _) in aus.items():
            neu = auswerten.tisch_finden(linse.punkte(auswerten.mitteln(bilder[:auswerten.BILDER])))
            if neu is not None and neu.lage[2, 3] > 0.15:
                self.tisch[modus] = neu
        neu = self.tisch['fein']
        if abs(neu.neigung - alt.neigung) > VERSCHOBEN[0] or abs(neu.lage[2, 3] - alt.lage[2, 3]) > VERSCHOBEN[1]:
            self.dialog.sagen('Die Kamera steht anders als vorhin. Das macht nichts, ich rechne mit der neuen Stellung.')

    def _messen(self, aufnahme, modus, name):
        linse, bilder, _ = aufnahme
        return auswerten.gegenstand(bilder, linse, self.tisch[modus], ART.get(name, name), self.cfg)

    def _vergleichen(self, aufnahme, modus, name):
        """Alles, was sich über den Gegenstand in diesem Modus sagen lässt, für den Bericht."""
        m, art, tisch = self._messen(aufnahme, modus, name), ART.get(name, name), self.tisch[modus]
        if not m.ok:
            return {'ok': False, 'grund': m.reason}
        bild, linse = auswerten.fuer_den_arm(aufnahme[1], aufnahme[0], self.cfg['messen']['saum'])
        rauschen = self.bericht['leerer_tisch'][modus].get('rauschen_mm', 0.0) / 1000 / math.sqrt(auswerten.BILDER)
        zellen, punkte = auswerten.geister(bild, linse, tisch, m, art, rauschen)
        return {'ok': True, 'breite_mm': round(1000 * m.width, 1), 'laenge_mm': round(1000 * m.length, 1), 'hoehe_mm': round(1000 * m.height, 1),
                'mitte_mm': [round(1000 * float(v), 1) for v in m.center[:2]], 'punkte': int(m.points), 'gesehen': round(auswerten.gesehen(bild, linse, tisch, m, art), 2),
                'geister_zellen': zellen, 'geister_je_tausend': round(punkte, 1), 'rand_gesehen': auswerten.raender(bild, linse, tisch, m, art)}

    @staticmethod
    def _urteil(fein, zahlen, eckig):
        if not fein['ok']:
            return f'nicht gemessen ({fein["grund"]})', False
        breit, lang, hoch = min(zahlen[:-1]), max(zahlen[:-1]), zahlen[-1]
        paare = [('breite_mm', 'breit', breit), *([('laenge_mm', 'lang', lang)] if eckig else []), ('hoehe_mm', 'hoch', hoch)]
        text = ', '.join(f'{fein[was]:.0f} statt {soll:.0f} mm {wort}' for was, wort, soll in paare)
        if fein['gesehen'] < 0.7:
            text += f' (zu glatt: sie sieht nur {100 * fein["gesehen"]:.0f} % seiner Seite)'
        return text, all(abs(fein[was] - soll) <= GENAU for was, _, soll in paare)

    def _hilfe(self, aufnahme, m, versuch=0):
        """Was die Person ändern kann, oder '': Es steht richtig, aber die Kamera misst es nicht."""
        linse, bilder, _ = aufnahme
        wo = auswerten.wo_steht_etwas(bilder[0], linse, self.tisch['fein'])
        if m.reason == auswerten.ABGESCHNITTEN:
            return 'Es ragt aus dem Bild. Bitte ein Stück von der Kamera weg schieben oder die Kamera höher stellen.'
        if 'Zweifel' in m.reason:
            return 'Da stehen zwei Dinge nebeneinander. Bitte nur eines stehen lassen.'
        if wo is None:
            return '' if versuch else 'Ich sehe nichts auf dem Tisch. Bitte prüfen, ob es im Blick der Kamera steht. Wenn ja, einfach noch einmal.'
        return self._schieben(wo)

    def massstab(self):
        """Misst sie alles zu groß oder zu klein? Die Höhen zusammen sind genauer als jede einzelne. Der dünne Rand eines Bechers zählt nicht."""
        paare = [(d['fein']['hoehe_mm'], d['zollstock_mm'][-1]) for d in self.bericht['dinge']
                 if d['ding'] != 'becher' and d['fein']['ok'] and d['fein']['gesehen'] > 0.5]
        if paare:
            zuviel = sum(a for a, _ in paare) / sum(b for _, b in paare) - 1.0
            self.bericht['massstab'] = round(1.0 + zuviel, 4)
            self.zeile('Maßstab', f'Höhen {abs(100 * zuviel):.1f} % zu {"groß" if zuviel > 0 else "klein"}', 'gut' if abs(zuviel) < MASSSTAB else 'schlecht')

    def nahbereich(self):
        self.dialog.weiter('\n3. Wie nah darf etwas sein?\nNimm eine Zeitschrift oder ein Buch mit buntem Umschlag und halte es flach vor die Kamera, eine Handbreit '
                           f'entfernt. Nach Enter gehst du {NAH_S:.0f} Sekunden lang langsam näher, bis du die Kamera fast berührst.')
        voreinstellung, groesse = self.modi['fein']
        self.kamera.waehlen(voreinstellung)
        self.dialog.sagen('Los, langsam näher ...')
        nah, beginn, strom = [], None, self.kamera.strom(groesse)
        try:
            for _, bild, (zeit, _) in strom:
                beginn = zeit if beginn is None else beginn
                h, b = bild.shape
                teil = bild[2 * h // 5:3 * h // 5, 2 * b // 5:3 * b // 5]
                da = teil[teil > 0]
                if len(da) > 0.6 * teil.size:
                    mitte = float(np.median(da))
                    if np.percentile(np.abs(da - mitte), 80) < 0.1 * mitte:         # eine Fläche, kein Durcheinander
                        nah.append(1000.0 * mitte)
                if zeit - beginn > NAH_S:
                    break
        finally:
            strom.close()
        self.dialog.sagen('Danke, das war alles.')
        kleinste = float(np.sort(nah)[min(len(nah) - 1, 4)]) if nah else math.inf         # fünf Bilder müssen es bestätigen
        self.bericht['nahbereich_mm'] = None if math.isinf(kleinste) else round(kleinste, 1)
        self.zeile('Nahbereich', 'nichts gemessen' if math.isinf(kleinste) else f'misst ab {kleinste:.0f} mm', 'gut' if kleinste <= NAH else 'schlecht')

    def lauf(self):
        self.vorstellen()
        self.leerer_tisch()
        self.dialog.sagen('\n2. Gegenstände\nDu misst jeden mit dem Zollstock und stellst ihn hin, dann messe ich ihn mit der Kamera.')
        for name, was in DINGE:
            self.ding(name, was)
        while (noch := self.dialog.frage('\nNoch einen Gegenstand messen? (dose, flasche, becher, schachtel oder nein)',
                                         ('nein', *(n for n, _ in DINGE)))) != 'nein':
            self.ding(noch, dict(DINGE)[noch])
        self.massstab()
        self.nahbereich()
        self.bericht['ergebnis'] = [list(z) for z in self.zeilen]
        self.sichern(self.bericht)
        return zeigen(self.dialog, 'Kameratest', self.zeilen)


class Gespraech(Dialog):
    def zahlen(self, text, anzahl):
        """anzahl Zahlen in mm, oder [], wenn nichts eingegeben wird. Kleine Zahlen sind wohl cm."""
        while True:
            teile = input(f'{text}\n> ').replace(',', '.').split()
            try:
                werte = [float(t) for t in teile]
            except ValueError:
                werte = [-1.0]
            if not teile:
                return []
            if len(werte) == anzahl and min(werte) > 0:
                return [10 * w for w in werte] if max(werte) < 40 else werte
            print(f'Bitte {anzahl} Zahlen mit Leerzeichen dazwischen.')


def main(argumente=()):
    nur_licht = 'licht' in argumente
    wer = os.environ.get('SUDO_USER')                           # mit sudo gestartet: Die Dateien gehören trotzdem der Person
    ordner = Path(f'~{wer or ""}').expanduser() / 'kameratest'
    datei, sichern = ablage(ordner, 'lichttest' if nur_licht else 'kameratest')
    alles, dialog = {}, Gespraech()

    def gehoert(pfad):
        if wer and pfad.exists():
            os.chown(pfad, int(os.environ['SUDO_UID']), int(os.environ['SUDO_GID']))

    def speichern(bericht):
        sichern(bericht)
        np.savez_compressed(datei.with_suffix('.npz'), **alles)
        for pfad in (ordner, datei, datei.with_suffix('.npz')):
            gehoert(pfad)

    def bilder(name, tiefe):
        alles[name] = np.where(tiefe < auswerten.WEIT, np.rint(tiefe * 10000), 0).astype(np.uint16)        # Zehntelmillimeter

    dialog.sagen('Kameratest für die Handkamera. Es bewegt sich nichts. Aufhören geht jederzeit mit Strg+C.')
    kamera = test = gut = None
    try:
        kamera = Gemini()
        test = (Lichttest if nur_licht else Kameratest)(dialog, kamera, speichern, bilder, Livebild(kamera.vorschau))
        gut = test.lauf()
        kamera.schliessen()
    except KeineKamera as e:
        dialog.sagen(f'\n{e}')
    except (KeyboardInterrupt, EOFError):
        dialog.sagen('\nAbgebrochen.')
    except Exception as e:                                      # was schon gemessen ist, soll nicht verloren gehen
        dialog.sagen(f'\nDas hat nicht geklappt ({type(e).__name__}: {e}). Bitte das Kabel neu stecken, andere Programme mit der Kamera schließen und '
                     'noch einmal starten. Klappt es wieder nicht, schick mir diesen Text.')
        if test:
            test.bericht['fehler'] = traceback.format_exc()
    if gut is None and kamera:
        try:
            kamera.schliessen()
        except KeineKamera:
            pass                                                # sie ist wohl abgezogen. Der Bericht nennt die alte Einstellung
    if alles:
        speichern(test.bericht)
        dialog.sagen(f'\nGespeichert um {time.strftime("%H:%M")}. Bitte lade diese beiden Dateien in den Chat:\n  {datei}\n  {datei.with_suffix(".npz")}\n'
                          'Auf dem Mac öffnet dieser Befehl den Ordner: open ~/kameratest')
    return 1 if gut is None else 0 if gut else 2


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
