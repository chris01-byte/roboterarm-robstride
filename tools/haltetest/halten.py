"""Hält ein echter RobStride-Motor seine Stellung, wenn der Bus wegfällt? Ohne ROS.

Darauf beruht, dass der Arm bei keinem Aussetzer fällt (docs/fallsicherheit.md). Ein Motor liegt am Tisch, die Person dreht
von Hand am Abtrieb und zieht das USB-Kabel. Der Motor bekommt höchstens 1 Nm und nie den Befehl, sich zu bewegen.

Der lange Test (--lang) prüft, was die Stromplatine des HomeMy braucht: Fällt der ganze Rechner aus, lässt sie den Armen bis
zu 10 Minuten den Strom, und die Motoren müssen so lange allein halten.
"""
import math
import statistics
import time

import motor as m
from haltsperre import BREMSE, GRENZE, KD, KP, WERTE, Haltsperre
from motor import zahl
from roboterarm_robstride import protocol as p
from roboterarm_robstride.anschluss import AnschlussFehler

ABSENDER = 253                              # wie host_id in motoren.yaml: der Treiber
WERK = {profil.torque: profil for profil in p.PROFILES.values()}        # Momentgrenze ab Werk -> Motortyp
FEHLER = {p.FAULT_UNDERVOLTAGE: 'Unterspannung', p.FAULT_OVERCURRENT: 'Überstrom', p.FAULT_ENCODER: 'Encoder',
          p.FAULT_OVERTEMPERATURE: 'zu heiß', p.FAULT_STALL: 'blockiert', p.FAULT_UNCALIBRATED: 'nicht kalibriert'}
TAKT = 0.02             # Abstand der Sollwerte, s
AUSLENKEN = 2.0         # so weit muss die Person ihn drehen, Grad
ZURUECK = 1.0           # so nah muss er danach wieder an seiner Stellung sein, Grad
OHNE_KABEL = 60.0       # so lange muss er ohne Bus halten, s
LANGE = 600.0           # und so lange im langen Test: So lange lässt die Stromplatine des HomeMy den Strom an, s
STUMM = 60.0            # im langen Test: so lange schweigt das Programm bei gestecktem Kabel, s
KURZ, AUSSETZER = 5.0, 10       # im langen Test: so lange ist das Kabel bei jedem kurzen Aussetzer ab, s, und so viele sind es
ZWISCHEN = 60.0         # beim Warten meldet sich das Programm so oft, s
GEDULD = 60.0           # so lange wartet jeder Schritt auf die Person, s
DREHUNG = 90.0          # so weit soll sie ihn beim Bremsen drehen, Grad
UEBER = 5.0             # ab hier brächte er ohne Momentgrenze fast das Doppelte auf, Grad
PROBEN = 10             # so viele Messungen jenseits davon, zusammen 0,2 s
ZUVIEL = 1.3 * GRENZE   # misst er dort mehr, hält er die Grenze nicht ein, Nm
OHNE_STROM = 10.0       # so lange dreht die Person ohne Strom, s

VORHER = f'''Dieser Test gibt dem Motor zum ersten Mal Kraft, höchstens {zahl(GRENZE, 0)} Nm. Er hält damit nur fest, wo er gerade steht.

  - Ein Motor allein am Board, er liegt fest auf dem Tisch. Am Abtrieb ist höchstens die Winkelscheibe.
  - Kein anderes Programm spricht mit dem Motor.
  - Der Schalter des Netzteils ist in Reichweite. Netzteil aus heißt Motor aus, das geht immer.
  - Wichtig: Der Motor hält auch, wenn das Programm endet oder das Kabel ab ist. Genau das prüfen wir.
'''


class Abbruch(Exception):
    """Mit einer Meldung, die sagt, was zu tun ist."""


class Haltemotor(m.Motor):
    def __init__(self, oeffnen):
        super().__init__(oeffnen, absender=ABSENDER, sperre=Haltsperre)
        self.profil, self.stellung = None, None

    def _rueckmeldung(self, rahmen, frist=None):
        """Schickt eine Nachricht. Was der Motor darauf meldet, oder None."""
        self.sperre.send(rahmen)
        for r in self._rahmen(frist or self.frist):
            if r.type == p.TYPE_FEEDBACK and r.area & 0xFF == self.nummer:
                return p.decode_feedback(r, self.profil)
        return None

    def sicher_gemeldet(self, rahmen):
        for _ in range(5):
            if (fb := self._rueckmeldung(rahmen)) is not None:
                return fb
        raise m.KeineAntwort('Rückmeldung')

    def halt(self):
        """Motor aus. Liefert, was er dabei meldet. Die erste Rückmeldung kann noch zum Sollwert davor gehören."""
        for _ in range(5):
            fb = self.sicher_gemeldet(p.make_stop(self.nummer, self.absender))
            if fb.mode == p.MODE_RESET:
                break
        return fb

    def stellen(self):
        """Die drei Werte schreiben und zurücklesen."""
        for index, wert in WERTE.items():
            self.sicher_gemeldet(p.make_write_param(self.nummer, self.absender, index, wert))
            if abs(p.param_unpack(index, self.fragen(index)) - wert) > 1e-3:
                raise Abbruch(f'Der Motor übernimmt den Wert {p.PARAMS[index][0]} nicht. Er bekommt keine Kraft.')

    def nachsehen(self):
        """Betriebsart und Winkel, ohne einen neuen Sollwert: Die Momentgrenze noch einmal schreiben ändert nichts."""
        return self.sicher_gemeldet(p.make_write_param(self.nummer, self.absender, p.PARAM_LIMIT_TORQUE, GRENZE))

    def abweichung(self, fb):
        return math.degrees(fb.position - self.stellung)

    def halten(self):
        return p.make_motion(self.nummer, self.profil, self.stellung, 0.0, 0.0, KP, KD)

    def bremsen(self):
        return p.make_motion(self.nummer, self.profil, 0.0, 0.0, 0.0, 0.0, BREMSE)

    def lauf(self, rahmen, fertig, frist):
        """Schickt den Sollwert alle 20 ms, bis fertig(Rückmeldung) stimmt. False, wenn die Zeit vorher um ist."""
        ende = time.monotonic() + frist
        while time.monotonic() < ende:
            naechster = time.monotonic() + TAKT
            if (fb := self._rueckmeldung(rahmen, TAKT)) is not None:
                if fb.mode != p.MODE_RUN:
                    raise Abbruch('Der Motor hat sich von selbst abgeschaltet.' + (
                        f' Er meldet: {fehlertext(fb.faults)}.' if fb.faults else ''))
                if fertig(fb):
                    return True
            time.sleep(max(0.0, naechster - time.monotonic()))
        return False


def fehlertext(bits):
    return ', '.join(text for bit, text in FEHLER.items() if bits & bit)


def vorbereiten(mot, dialog):
    """Genau ein gesunder Motor, der steht. Liefert, was über ihn bekannt ist."""
    da = mot.suchen()
    if len({kennung for _, kennung in da}) != 1:
        raise Abbruch('Kein Motor antwortet. Strom, Stecker und Kabel prüfen.' if not da else
                      f'Es antworten {len(da)} Motoren. Bitte nur einen anstecken.')
    mot.nummer, mot.kennung = min(da)
    grenze = m.f32(mot.fragen(p.PARAM_LIMIT_TORQUE))
    mot.profil = WERK.get(round(grenze, 1))
    if mot.profil is None:
        raise Abbruch(f'Die Momentgrenze steht auf {zahl(grenze)} Nm, nicht wie ab Werk auf 17 oder 14. Netzteil aus- und '
                      'einschalten, dann neu starten.')
    zustand = mot.halt()
    if zustand.faults:
        raise Abbruch(f'Der Motor meldet einen Fehler: {fehlertext(zustand.faults)}. Erst den Grund klären.')
    spannung = m.f32(mot.fragen(p.PARAM_VBUS))
    if spannung < 20.0:
        raise Abbruch(f'Am Motor liegen nur {zahl(spannung)} V an, er braucht mindestens 24 V.')
    dialog.sagen(f'\n{mot.profil.name} mit der Nummer {mot.nummer}, {zahl(spannung)} V, {zahl(zustand.temperature, 0)} °C, '
                 'kein Fehler.')
    return dict(typ=mot.profil.name, nummer=mot.nummer, kennung=f'{mot.kennung:016x}', spannung=round(spannung, 2),
                temperatur=round(zustand.temperature, 1))


def feder(mot, dialog):
    """Die Person lenkt den Motor aus, er kommt zurück. (größte Auslenkung, Rest danach) in Grad oder None."""
    weiteste = [0.0]

    def fertig(fb):
        ab = mot.abweichung(fb)
        weiteste[0] = max(weiteste[0], ab, key=abs)
        return abs(weiteste[0]) >= AUSLENKEN and abs(ab) <= ZURUECK
    dialog.sagen('\nDer Motor hält. Dreh den Abtrieb von Hand ein paar Grad gegen seinen Widerstand und lass wieder los.')
    if not mot.lauf(mot.halten(), fertig, GEDULD):
        return None
    fb = mot.nachsehen()
    return abs(weiteste[0]), abs(mot.abweichung(fb))


def warten(dialog, dauer, danach=0.0):
    """Wartet und sagt zwischendurch, wie lange noch, samt dem, was danach kommt. Sonst denkt die Person, das Programm hängt."""
    ende = time.monotonic() + dauer
    while (bleibt := ende - time.monotonic()) > 0:
        time.sleep(min(bleibt, bleibt % ZWISCHEN or ZWISCHEN))
        if (bleibt := ende - time.monotonic()) > 1.0:
            minuten = round((bleibt + danach) / 60)
            dialog.sagen(f'Noch {minuten} Minute{"n" if minuten != 1 else ""}.')


def kabel_ab(mot, dialog, text):
    """Hält, bis die Person das USB-Kabel zieht. False: Sie hat es nicht getan."""
    dialog.sagen(text)
    try:
        return mot.lauf(mot.halten(), lambda fb: False, GEDULD)
    except AnschlussFehler:
        return True


def kabel_dran(mot):
    """Wartet auf das Kabel. Liefert, was der Motor meldet, noch bevor er etwas Neues zu hören bekommt."""
    ende = time.monotonic() + GEDULD
    while True:
        try:
            mot.neu_verbinden()
            return mot.nachsehen()
        except (AnschlussFehler, m.KeineAntwort):
            if time.monotonic() > ende:
                raise Abbruch('Nach dem Einstecken antwortet der Motor nicht. Schalte das Netzteil aus.') from None
            time.sleep(0.5 * TAKT + 0.2)


def befund(mot, fb, seit, vorher):
    """Hält er noch, und wo? seit: Zeitpunkt des letzten Sollwerts. vorher: seine Temperatur da, °C."""
    daneben = abs(mot.abweichung(fb))
    return dict(sekunden=round(time.monotonic() - seit, 1), daneben=daneben, betriebsart=fb.mode, vorher=round(vorher, 1),
                nachher=round(fb.temperature, 1), haelt=fb.mode == p.MODE_RUN and daneben <= ZURUECK)


def in_worten(b):
    """Ein Befund als Text für das Ergebnis."""
    return (f'{b["sekunden"]:.0f} s ohne Sollwert, danach {zahl(b["daneben"])}° daneben, '
            f'{"noch in Betrieb" if b["betriebsart"] == p.MODE_RUN else "ausgeschaltet"}, '
            f'{zahl(b["nachher"], 0)} °C (vorher {zahl(b["vorher"], 0)})')


def stumm(mot, dialog):
    """Das Kabel bleibt stecken, das Programm sagt nichts mehr: So ist es, wenn der Treiber abstürzt. Liefert den Befund."""
    dialog.sagen(f'\nJetzt schweige ich {STUMM:.0f} Sekunden. Das Kabel bleibt stecken. Finger weg vom Abtrieb, du musst nichts tun.')
    vorher = mot.sicher_gemeldet(mot.halten()).temperature
    seit = time.monotonic()
    warten(dialog, STUMM)
    return befund(mot, mot.nachsehen(), seit, vorher)


def ohne_kabel(mot, dialog, dauer):
    """Die Person zieht das USB-Kabel. Liefert danach den Befund, None: Es blieb stecken."""
    vorher = mot.nachsehen().temperature
    if not kabel_ab(mot, dialog, '\nJetzt das Wichtigste: Zieh das USB-Kabel am Rechner ab.'):
        return None
    seit = time.monotonic()
    dialog.sagen('Das Kabel ist ab. Dreh in der nächsten Minute wieder ein paar Grad am Abtrieb und lass los: Wehrt er sich '
                 'noch genauso?')
    if dauer > OHNE_KABEL:
        dialog.sagen(f'Danach lässt du ihn in Ruhe. Es dauert {dauer / 60:.0f} Minuten, ich sage jede Minute Bescheid.')
        warten(dialog, dauer - OHNE_KABEL, danach=OHNE_KABEL)
        dialog.sagen('Die letzte Minute. Dreh jetzt noch einmal ein paar Grad und lass los: Wehrt er sich immer noch genauso?')
    else:
        dialog.sagen(f'Ich melde mich in {dauer:.0f} Sekunden.')
    time.sleep(min(dauer, OHNE_KABEL))
    dialog.sagen('Lass den Abtrieb los und steck das Kabel wieder ein.')
    return befund(mot, kabel_dran(mot), seit, vorher)


def aussetzer(mot, dialog):
    """Das Kabel geht mehrmals kurz ab. Liefert die Befunde bis zum ersten schlechten. Weniger als AUSSETZER: Es blieb stecken."""
    befunde = []
    for n in range(1, AUSSETZER + 1):
        vorher = mot.nachsehen().temperature
        if not kabel_ab(mot, dialog, f'\nKurzer Aussetzer {n} von {AUSSETZER}: Zieh das USB-Kabel ab.'):
            break
        seit = time.monotonic()
        if n == AUSSETZER:
            dialog.sagen('Der letzte. Dreh noch einmal ein paar Grad am Abtrieb und lass los: Wehrt er sich genauso?')
            time.sleep(2 * KURZ)
        time.sleep(KURZ)
        dialog.sagen('Lass den Abtrieb los und steck das Kabel wieder ein.' if n == AUSSETZER else 'Steck es wieder ein.')
        befunde.append(befund(mot, kabel_dran(mot), seit, vorher))
        if not befunde[-1]['haelt']:
            break
        dialog.sagen(f'Er hält noch, {zahl(befunde[-1]["daneben"], 2)}° daneben.')
    return befunde


def grenze(mot, dialog):
    """Die Person drückt ihn weiter, als er mit seiner Kraft halten kann. (Winkel in Grad, sein Moment dort in Nm) oder None.

    Danach muss er sofort weich werden: Aus dieser Stellung schnellte er sonst zurück.
    """
    proben = []

    def fertig(fb):
        if (ab := abs(mot.abweichung(fb))) >= UEBER:
            proben.append((ab, abs(fb.torque)))
        return len(proben) >= PROBEN
    dialog.sagen('\nJetzt seine Kraftgrenze. Dreh den Abtrieb langsam weiter gegen den Widerstand, bis ich mich melde. Nach '
                 'etwa 3° wird es nicht mehr schwerer, dann noch ein Stück.')
    if not mot.lauf(mot.halten(), fertig, GEDULD):
        return None
    return statistics.median(ab for ab, _ in proben), statistics.median(nm for _, nm in proben)


def bremse(mot, dialog):
    """Nur noch bremsen, wie beim Absenken des Arms. Liefert (gedreht in Grad, gemessene Dämpfung) oder None."""
    weg, zuletzt, proben = [0.0], [None], []

    def fertig(fb):
        if zuletzt[0] is not None:
            weg[0] += abs(math.degrees(fb.position - zuletzt[0]))
        zuletzt[0] = fb.position
        if abs(fb.velocity) > 0.5 and abs(fb.torque) < 0.9 * GRENZE:
            proben.append(-fb.torque / fb.velocity)
        return weg[0] >= DREHUNG
    dialog.sagen('\nJetzt hält er nicht mehr, er bremst nur noch. So senkt sich später der Arm ab. Dreh den Abtrieb eine '
                 'Viertelumdrehung, erst langsam, dann schneller.')
    if not mot.lauf(mot.bremsen(), fertig, GEDULD):
        return None
    return weg[0], statistics.median(proben) if len(proben) >= 3 else None


def ohne_strom(mot, dialog):
    """Die Person dreht ohne Strom. Schnell gedreht erzeugt der Motor selbst welchen: Läuft seine Elektronik davon an?

    (Antwort der Person, angelaufen) oder None, wenn das Netzteil anbleibt.
    """
    dialog.ausschalten('\nSchalte das Netzteil aus. Das USB-Kabel bleibt stecken.')
    ende = time.monotonic() + GEDULD
    while mot.sicher(mot.antwortet):
        if time.monotonic() > ende:
            return None
    dialog.sagen(f'Er ist aus. Dreh den Abtrieb jetzt {OHNE_STROM:.0f} Sekunden lang, erst langsam, dann so ruckartig du '
                 'kannst.')
    ende, wach = time.monotonic() + OHNE_STROM, False
    while time.monotonic() < ende:
        wach = bool(mot.sicher(mot.antwortet)) or wach
    return dialog.frage('Wurde er beim ruckartigen Drehen deutlich schwerer, wie in Honig? (ja/nein/unklar)',
                        ['ja', 'nein', 'unklar']), wach


def ablauf(mot, dialog, sichern, lang=False):
    """Der ganze Test. Liefert das Ergebnis mit den Zeilen für die Anzeige."""
    dialog.sagen(VORHER)
    dialog.weiter('Netzteil einschalten, eine Sekunde warten.')
    time.sleep(m.ANLAUF)
    ergebnis = dict(motor=vorbereiten(mot, dialog), grenze_nm=GRENZE, lang=lang, zeilen=[])
    zeilen = ergebnis['zeilen']

    def zeile(name, text, urteil, **werte):
        zeilen.append((name, text, urteil))
        ergebnis.update(werte)
        sichern(ergebnis)
    if dialog.frage('\nGibst du den Motor frei? Finger weg vom Abtrieb, dann schreib: freigeben (oder nein)',
                    ['freigeben', 'nein']) != 'freigeben':
        raise Abbruch('Nicht freigegeben. Der Motor hat keine Kraft bekommen.')
    mot.stellen()
    mot.stellung = mot.halt().position
    mot.sperre.freigeben(mot.profil, mot.stellung)
    try:
        mot.sicher_gemeldet(p.make_enable(mot.nummer, mot.absender))
        if (werte := feder(mot, dialog)) is None:
            zeile('Hält der Motor seine Stellung?', 'nicht ausprobiert, niemand hat gedreht', 'offen')
        else:
            zeile('Hält der Motor seine Stellung?', f'ja: {zahl(werte[0])}° ausgelenkt, danach {zahl(werte[1])}° daneben',
                  'gut', feder=werte)
        if lang:
            b = stumm(mot, dialog)
            zeile('Hält er, wenn das Programm schweigt?', f'{"ja" if b["haelt"] else "nein"}: {in_worten(b)}',
                  'gut' if b['haelt'] else 'schlecht', stumm=b)
            if b['betriebsart'] != p.MODE_RUN:
                return ergebnis
        if (b := ohne_kabel(mot, dialog, LANGE if lang else OHNE_KABEL)) is None:
            zeile('Hält er auch ohne USB-Kabel?', 'nicht ausprobiert, das Kabel blieb stecken', 'offen')
        else:
            b['gewehrt'] = dialog.frage('Hat er sich ohne Kabel genauso gewehrt wie vorher? (ja/nein)', ['ja', 'nein'])
            haelt = b['haelt'] and b['gewehrt'] == 'ja'
            zeile('Hält er auch ohne USB-Kabel?', f'{"ja" if haelt else "nein"}: {in_worten(b)}, an der Hand '
                  f'{"genauso" if b["gewehrt"] == "ja" else "nicht mehr"}', 'gut' if haelt else 'schlecht', ohne_kabel=b)
            if b['betriebsart'] != p.MODE_RUN:
                return ergebnis
        if lang:
            alle, name = aussetzer(mot, dialog), f'Hält er bei {AUSSETZER} kurzen Aussetzern?'
            if alle and not alle[-1]['haelt']:
                zeile(name, f'nein, beim {len(alle)}. nicht: {in_worten(alle[-1])}', 'schlecht', aussetzer=alle)
                if alle[-1]['betriebsart'] != p.MODE_RUN:
                    return ergebnis
            elif len(alle) < AUSSETZER:
                zeile(name, f'nur {len(alle)} ausprobiert, dann blieb das Kabel stecken', 'offen', aussetzer=alle)
            else:
                gewehrt = dialog.frage('Hat er sich beim letzten Mal genauso gewehrt? (ja/nein)', ['ja', 'nein'])
                zeile(name, f'{"ja" if gewehrt == "ja" else "nein"}: immer in Betrieb, höchstens '
                      f'{zahl(max(b["daneben"] for b in alle), 2)}° daneben, an der Hand '
                      f'{"genauso" if gewehrt == "ja" else "nicht mehr"}',
                      'gut' if gewehrt == 'ja' else 'schlecht', aussetzer=alle)
        if (werte := grenze(mot, dialog)) is None:
            zeile(f'Drückt er höchstens mit {zahl(GRENZE, 0)} Nm?', 'nicht ausprobiert, niemand hat gedreht', 'offen')
        else:
            winkel, moment = werte
            zeile(f'Drückt er höchstens mit {zahl(GRENZE, 0)} Nm?', f'{"ja" if moment <= ZUVIEL else "nein"}: '
                  f'{zahl(moment, 2)} Nm bei {zahl(winkel)}°, ohne Grenze wären es {zahl(KP * math.radians(winkel))} Nm',
                  'gut' if moment <= ZUVIEL else 'schlecht', grenze=werte)
        if (werte := bremse(mot, dialog)) is None:
            zeile('Bremst er auf Befehl nur noch?', 'nicht ausprobiert, niemand hat gedreht', 'offen')
        else:
            weg, kd = werte
            passt = kd is not None and 0.5 * BREMSE < kd < 2.0 * BREMSE
            zeile('Bremst er auf Befehl nur noch?', f'ja: {weg:.0f}° gedreht, ' + (
                f'Dämpfung {zahl(kd, 2)} statt {zahl(BREMSE, 2)} Nm s/rad' if kd is not None else 'Dämpfung nicht messbar'),
                'gut' if passt else 'offen', bremse=werte)
    finally:
        mot.sperre.sperren()
        aus = None
        try:
            aus = mot.halt()
        except (AnschlussFehler, m.KeineAntwort):
            dialog.sagen('\nACHTUNG: Der Motor hat das Abschalten nicht bestätigt und hält womöglich noch. Netzteil aus!')
    zeile('Geht er danach aus?', 'ja' if aus and aus.mode == p.MODE_RESET else 'nicht bestätigt',
          'gut' if aus and aus.mode == p.MODE_RESET else 'schlecht')
    if (werte := ohne_strom(mot, dialog)) is None:
        zeile('Bremst er ohne Strom, wenn man ihn schnell dreht?', 'nicht ausprobiert, das Netzteil blieb an', 'offen')
    else:
        antwort, wach = werte
        zeile('Bremst er ohne Strom, wenn man ihn schnell dreht?', f'{antwort}, seine Elektronik ' + (
            'lief dabei von selbst an' if wach else 'blieb dabei aus'), 'offen', ohne_strom=antwort, angelaufen=wach)
    return ergebnis
