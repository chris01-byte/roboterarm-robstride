"""Motoren einrichten, ohne sie freizugeben. Ohne ROS.

nummer      ein Motor am Tisch: CAN-Nummer und Zählung von -180 bis 180 Grad (zero_sta 1)
nullpunkt   der hängende Arm: passt jeder Motor zu seinem Gelenk, wie herum zählt er, dann der Nullpunkt
pruefen     nur lesen: was am Bus steckt
zurueck     Nummer und Zählung wie vor dem Einrichten

Vor dem ersten Schreibbefehl liegen die alten Werte in einer Datei. Jeder geschriebene Wert wird zurückgelesen. Ob der
Motor ihn wirklich gespeichert hat, zeigt erst Aus- und Einschalten, deshalb endet jeder Schritt damit.
"""
import time
from collections import Counter

import motor as m
from motor import rest, zahl
from roboterarm_robstride import protocol as p
from sperre import Einrichtsperre

ABSENDER = 253                              # wie host_id in motoren.yaml: der Treiber
WERK = {profil.torque: name for name, profil in p.PROFILES.items()}     # Momentgrenze ab Werk -> Motortyp
GRENZE, ZAEHLUNG = p.PARAM_LIMIT_TORQUE, p.PARAM_ZERO_STA
# Ändern sich von selbst: der Winkel beim Einschalten, dann Winkel, Strom, Drehzahl, Spannung und Umdrehungen
MESSWERTE = (p.PARAM_LOC_REF, *range(0x7019, 0x701E))
EINSTELLUNGEN = [i for i in (*range(0x2000, 0x2030), *range(0x7005, 0x7030)) if i not in MESSWERTE]
FEHLER = {p.FAULT_UNDERVOLTAGE: 'Unterspannung', p.FAULT_OVERCURRENT: 'Überstrom', p.FAULT_ENCODER: 'Encoder',
          p.FAULT_OVERTEMPERATURE: 'zu heiß', p.FAULT_STALL: 'blockiert', p.FAULT_UNCALIBRATED: 'nicht kalibriert'}
ZAEHLT = {0: '0 bis 360°', 1: '-180 bis 180°'}             # zero_sta: so zählt der Motor nach dem Einschalten
VERGESSEN = 'nicht gespeichert. Firmware mit dem RobStride-Programm aktualisieren, dann noch einmal'

ANTWORT = 1.0           # so lange auf die Antwort auf einen Befehl warten, s
SPEICHERN = 1.0         # Zeit zum Schreiben in den Festspeicher, s
LAUSCHEN = 1.0          # erst hören, ob schon jemand am Bus spricht, s
RUHE = 0.5              # Abstand zweier Messungen, die gleich sein müssen, s
GEDULD = 30.0           # danach kommt ein Hinweis, s
DREHZEIT = 120.0        # danach geht es ohne die Probe weiter, s

WEG = 10.0              # so weit muss die Person ein Gelenk bewegen, Grad am Gelenk
VORN = 5.0              # so genau muss J5 von innen nach vorn um 90 Grad gedreht sein, Grad
NEGATIV = (-170.0, -10.0)       # Winkel, den Zählen von 0 und von -180 Grad verschieden melden
GENAU = 3.0             # so weit dürfen Winkel vor und nach dem Ausschalten auseinanderliegen, Grad

# Was die Person bewegt, und ob das im Vertrag (contracts/gelenke.md) plus oder minus ist. Gilt für beide Arme.
BEWEGUNG = {
    'J1': ('Dreh den ganzen Arm an der Schulter, bis die Kamera von innen ein Stück nach vorn gewandert ist', -1),
    'J2': ('Heb den Oberarm nach vorn', 1),
    'J3': ('Halt die Schulter fest und dreh den Oberarm, bis die Kamera von innen ein Stück nach vorn gewandert ist',
           -1),
    'J4': ('Heb den Unterarm nach vorn', 1),
    'J5': ('Dreh nur den Unterarm, bis die Kamera genau nach vorn zeigt (90°), und lass ihn so stehen', 1),
    'J6': ('Schwenk den Greifer nach außen, von der Kamera weg', -1),      # innen ist gleich der Roboter
}
NULLSTELLUNG = '''Richte den Arm jetzt genau aus:
  - Ober- und Unterarm hängen senkrecht, der Greifer zeigt nach unten.
  - Die Achsen von J2 und J4 liegen genau quer, also von links nach rechts.
  - Die Kamera ist genau innen, zum Roboter hin.
Fertig?'''
VORHER_ARM = '''Vor dem Einschalten:
  - Der Arm hängt frei, unter ihm ist Platz. Die Kamera ist innen, also zum Roboter hin.
  - Der Greifer ist zu, sonst streifen die Finger den Roboter, wenn du die Kamera nach vorn drehst.
  - Kein Arm-Programm läuft. Das RobStride-Programm ist geschlossen.
  - Jeder Motor hat schon seine Nummer (Schritt „nummer“) und steckt am Bus.
Kein Motor bekommt Kraft, du bewegst den Arm von Hand.'''


class Abbruch(Exception):
    """Mit einer Meldung, die sagt, was zu tun ist."""


class Bus(m.Motor):
    """Motoren am RobStride-Board. Schreibt nur durch die Einrichtsperre, jede Nachricht einzeln erlaubt."""

    def __init__(self, oeffnen):
        super().__init__(oeffnen, absender=ABSENDER, sperre=Einrichtsperre)

    def lauschen(self):
        """Nachrichtenarten am Bus, nach denen niemand gefragt hat."""
        return {r.type for r in self._rahmen(LAUSCHEN)}

    def wert(self, index):
        roh = self.fragen(index)
        return None if roh is None else p.param_unpack(index, roh)

    def einstellungen(self, indizes=EINSTELLUNGEN):
        """Rohbytes aller Einstellungen. Die zwei, auf die es ankommt, fragt es notfalls mehrmals."""
        werte = self.alles(indizes)
        for index in {GRENZE, ZAEHLUNG} - set(werte):
            if (roh := self.fragen(index)) is not None:
                werte[index] = roh
        return werte

    def winkel_von(self, nummer):
        self.nummer = nummer
        return self.winkel()

    def zustand(self):
        """Hält den Motor an, falls er noch frei ist, und liest, was er dabei meldet. Löscht keinen Fehler."""
        for _ in range(3):
            self.sperre.send(p.make_stop(self.nummer, self.absender))
            for r in self._rahmen(self.frist):
                if r.type == p.TYPE_FEEDBACK and r.area & 0xFF == self.nummer:
                    return p.decode_feedback(r, p.PROFILES['RS02'])         # gelesen werden nur Betriebsart und Fehler
        raise m.KeineAntwort('Halt')

    def _befehl(self, rahmen, antwort=p.TYPE_FEEDBACK):
        """Schickt eine erlaubte Nachricht und wartet auf die Antwort. Ob sie wirkt, prüft der Aufrufer."""
        with self.sperre.erlaubt(rahmen):
            self.sperre.send(rahmen)
            for r in self._rahmen(ANTWORT):
                if r.type == antwort:
                    return

    def schreiben(self, index, wert):
        self._befehl(p.make_write_param(self.nummer, self.absender, index, wert))
        if abs(self.wert(index) - wert) > 1e-3:
            raise Abbruch(f'Der Motor übernimmt den Wert {p.PARAMS[index][0]} nicht. Nichts ist gespeichert, '
                          'aus- und einschalten stellt den alten Stand wieder her.')

    def umnummerieren(self, neu):
        alt = self.nummer
        self._befehl(p.make_set_can_id(alt, self.absender, neu), p.TYPE_GET_ID)
        da = self.suchen((alt, neu))
        if da != {(neu, self.kennung)}:
            wer = ', '.join(str(n) for n, _ in sorted(da)) or 'keiner'
            raise Abbruch(f'Der Motor hat die Nummer {neu} nicht sauber übernommen. Es antwortet: {wer}. '
                          'Aus- und einschalten, dann neu starten.')
        self.nummer = neu

    def nullen(self):
        """Der Winkel, in dem der Motor jetzt steht, wird null."""
        self._befehl(p.make_set_zero(self.nummer, self.absender))
        if abs(winkel := rest(self.winkel())) > 1.0:
            raise Abbruch(f'Motor {self.nummer} hat den Nullpunkt nicht übernommen, er meldet {zahl(winkel)}°.')

    def speichern(self):
        """Der Motor schreibt alle Einstellungen fest. So lange darf der Strom nicht weg."""
        self._befehl(p.make_save(self.nummer, self.absender))
        time.sleep(SPEICHERN)
        self.winkel()


# ---- gemeinsame Teile --------------------------------------------------------------------------------------------

def _allein(bus):
    """Bricht ab, wenn am Bus schon ein anderes Programm spricht. Danach erst wird gesendet."""
    if bus.lauschen() - {p.TYPE_GET_ID, p.TYPE_FAULT}:
        raise Abbruch('Am Bus spricht schon ein anderes Programm. Beende das Arm-Programm und das RobStride-Programm, '
                      'dann starte neu.')


def _suchen(bus, dialog, nachfragen=True):
    while not (da := bus.suchen()):
        if not nachfragen:
            raise Abbruch(m.STUMM)
        dialog.sagen(m.STUMM)
        dialog.weiter('Dann noch einmal suchen.')
        bus.neu_verbinden()
    for _ in range(2):                      # zwei Motoren mit derselben Nummer stören sich, nicht jede Antwort kommt an
        da |= bus.suchen({n for n, _ in da})
    return da


def _haelt_noch(bus, gelenke):
    """Bricht ab, wenn in einem Motor noch die Momentgrenze des Wächters steht. Dann hält er vielleicht noch den Arm, auch
    wenn kein Programm mehr läuft, und jeder Halt ließe ihn fallen. Deshalb kommt das vor dem ersten Halt."""
    for g in gelenke:
        bus.nummer = g.nummer
        if abs((bus.wert(GRENZE) or 0.0) - g.grenze) < 0.01:
            raise Abbruch(f'In Motor {g.nummer} stehen noch Werte aus dem Betrieb (limit_torque). Hält der Arm noch, dann '
                          'zuerst absenken: arm/freigeben mit false. Danach Motorstrom aus- und einschalten und neu starten.')


def _aufnehmen(bus, gelenk):
    """Alle Einstellungen eines Motors. Bricht ab, wenn man ihn so nicht einrichten darf."""
    zustand = bus.zustand()
    if zustand.mode != p.MODE_RESET:
        raise Abbruch(f'Motor {bus.nummer} lässt sich nicht anhalten. Strom ausschalten.')
    if zustand.faults:
        fehler = ', '.join(text for bit, text in FEHLER.items() if zustand.faults & bit)
        raise Abbruch(f'Motor {bus.nummer} meldet einen Fehler: {fehler}. Erst den Grund klären.')
    werte = bus.einstellungen()
    if fehlt := [p.PARAMS[i][0] for i in (GRENZE, ZAEHLUNG) if i not in werte]:
        raise Abbruch(f'Motor {bus.nummer} kennt {" und ".join(fehlt)} nicht. Seine Firmware ist vermutlich zu alt: '
                      'mit dem RobStride-Programm aktualisieren, dann neu starten.')
    if p.PARAM_CAN_TIMEOUT in werte and _wert(werte, p.PARAM_CAN_TIMEOUT):
        raise Abbruch(f'In Motor {bus.nummer} ist eine Überwachung eingestellt (canTimeout). Damit ließe er los, sobald '
                      'der Bus ausfällt. Motorstrom aus- und einschalten, dann neu starten. Steht sie dann immer noch da, '
                      'ist sie gespeichert: mit dem RobStride-Programm auf 0 stellen.')
    return werte


def _wert(werte, index):
    return p.param_unpack(index, werte[index])


def _typ(werte):
    """RS02 oder RS00, erkannt an der Momentgrenze ab Werk. None: keine von beiden."""
    return WERK.get(round(_wert(werte, GRENZE), 1))


def _zaehlt(sta):
    return ZAEHLT.get(sta, f'unbekannt (zero_sta {sta})')


def _strom(bus, dialog, an, motoren):
    """Wartet, bis alle diese Motoren antworten (an) oder keiner mehr. motoren: {Kennung: mögliche Nummern}.

    Liefert {Kennung: Nummer}. Zieht jemand das USB-Kabel, zählt das nicht als aus.
    """
    nummern = {n for moegliche in motoren.values() for n in moegliche}
    bis, folge = time.monotonic() + GEDULD, 0
    while True:
        da = bus.sicher(lambda: bus.suchen(nummern))
        gefunden = {kennung: n for n, kennung in da or ()}
        passt = da is not None and (set(motoren) <= set(gefunden) if an else not da)
        folge = folge + 1 if passt else 0
        if folge == 3:
            time.sleep(m.ANLAUF if an else 0)
            return gefunden
        if time.monotonic() > bis:
            fehlt = ', '.join(str(max(motoren[k])) for k in motoren if k not in gefunden)
            dialog.sagen(f'      Noch keine Antwort von Motor {fehlt}. Ist der Strom an, steckt alles?' if an else
                         '      Ein Motor antwortet noch. Ist der Strom wirklich aus?')
            bis = time.monotonic() + GEDULD
        time.sleep(m.TAKT)


def _aus_und_ein(bus, dialog, was, motoren, dabei=''):
    dialog.ausschalten(f'\n{was} jetzt AUSschalten.{dabei}')
    _strom(bus, dialog, False, motoren)
    dialog.einschalten(f'Aus. {was} wieder EINschalten.')
    return _strom(bus, dialog, True, motoren)


# ---- nummer und zurueck ------------------------------------------------------------------------------------------

def _negativ_drehen(bus, dialog):
    """Die Person dreht den Abtrieb auf einen Winkel, den beide Zählarten verschieden melden. False: tut sie nicht."""
    def steht_gut():
        winkel = rest(bus.winkel())
        time.sleep(RUHE)
        return NEGATIV[0] <= winkel <= NEGATIV[1] and abs(rest(bus.winkel() - winkel)) < 1

    if steht_gut():
        return True
    gezeigt, bis = rest(bus.winkel()), time.monotonic() + DREHZEIT
    dialog.bewegen(f'\nDreh den Abtrieb von Hand, bis hier etwa -90° steht, und lass ihn los. Jetzt: {zahl(gezeigt, 0)}°')
    while not (gut := steht_gut()) and time.monotonic() < bis:
        winkel = rest(bus.winkel())
        if abs(winkel - gezeigt) >= 10:
            gezeigt = winkel
            dialog.sagen(f'      {zahl(winkel, 0)}°')
    return gut


def _ein_motor(bus, dialog, nachfragen):
    """Findet den einzigen Motor am Board."""
    dialog.sagen(m.VORHER)
    if nachfragen:
        dialog.weiter('\nNetzteil einschalten.')
    _allein(bus)
    da = _suchen(bus, dialog, nachfragen)
    if len(da) > 1:
        raise Abbruch(f'Es antworten {len(da)} Motoren. Lass nur einen am Board und starte neu.')
    (bus.nummer, bus.kennung), = da
    bus.frist_anpassen()


def _typ_pruefen(gelenk, typ, dialog, nachfragen):
    if typ == gelenk.typ:
        return
    if typ:
        raise Abbruch(f'Das ist ein {typ}, {gelenk.name} braucht einen {gelenk.typ}. Nichts geändert.')
    if not nachfragen or dialog.frage(f'Steht auf dem Typenschild {gelenk.typ}? (ja/nein)', ('ja', 'nein')) != 'ja':
        raise Abbruch(f'Die Momentgrenze passt nicht zu einem {gelenk.typ} ab Werk. Nichts geändert.')


def _umstellen(bus, dialog, sichern, ziel, gelenk, nachfragen):
    """Der gemeinsame Weg von nummer und zurueck. ziel: (Nummer, zero_sta). gelenk None: ohne Typprüfung und Probe."""
    if gelenk:
        _haelt_noch(bus, [gelenk._replace(nummer=bus.nummer)])
    vorher = _aufnehmen(bus, gelenk)
    typ, alt = _typ(vorher), (bus.nummer, _wert(vorher, ZAEHLUNG))
    ergebnis = {'gelenk': gelenk and gelenk.name, 'kennung': f'{bus.kennung:016X}', 'typ': typ, 'alt': alt, 'neu': ziel,
                'vorher': vorher, 'zeilen': []}
    sichern(ergebnis)
    dialog.sagen(f'\nMotor gefunden: {typ or "Typ unklar"}, CAN-Nummer {alt[0]}, {zahl(bus.wert(p.PARAM_VBUS) or 0)} V, '
                 f'Momentgrenze {zahl(_wert(vorher, GRENZE))} Nm')
    if gelenk:
        _typ_pruefen(gelenk, typ, dialog, nachfragen)
    if alt == ziel:
        dialog.sagen('Nummer und Zählung stimmen schon. Ich prüfe nur, ob sie ohne Strom bleiben.')
    else:
        dialog.sagen(f'  CAN-Nummer  {alt[0]} -> {ziel[0]}\n  Zählung     {_zaehlt(alt[1])} -> {_zaehlt(ziel[1])}')
        if nachfragen and dialog.frage('So einrichten? (ja/nein)', ('ja', 'nein')) != 'ja':
            raise Abbruch('Nichts geändert.')
        dialog.sagen('Ich schreibe und speichere. Lass den Strom an.')
        if alt[1] != ziel[1]:
            bus.schreiben(ZAEHLUNG, ziel[1])
        if alt[0] != ziel[0]:
            bus.umnummerieren(ziel[0])
        bus.speichern()
        dialog.sagen(f'Geschrieben. Der Motor antwortet als Nummer {bus.nummer}.')
    if gelenk:
        bus.schreiben(GRENZE, gelenk.grenze)            # die Probe, siehe _urteil_probe
    eindeutig = _negativ_drehen(bus, dialog)
    winkel = rest(bus.winkel())

    gefunden = _aus_und_ein(bus, dialog, 'Das Netzteil', {bus.kennung: (alt[0], ziel[0])},
                            ' Den Abtrieb nicht mehr drehen.')
    bus.nummer = gefunden[bus.kennung]
    nachher, danach = bus.einstellungen(sorted(vorher)), bus.winkel()
    ergebnis.update(nachher=nachher, winkel_vor_dem_ausschalten=winkel, winkel_nach_dem_einschalten=danach,
                    gesendet=_gesendet(bus))
    ergebnis['zeilen'] = [_urteil_nummer(bus.nummer, ziel[0]),
                          _urteil_zaehlung(_wert(nachher, ZAEHLUNG), ziel[1], winkel, danach, eindeutig),
                          *([_urteil_probe(gelenk, vorher, nachher)] if gelenk else []),
                          _urteil_rest({'': (vorher, nachher)}, (ZAEHLUNG, GRENZE))]
    sichern(ergebnis)
    return ergebnis


def _urteil_nummer(ist, soll):
    if ist != soll:
        return 'CAN-Nummer', f'{ist} statt {soll}, {VERGESSEN}', 'schlecht'
    return 'CAN-Nummer', str(ist), 'gut'


def _urteil_zaehlung(ist, soll, winkel, danach, eindeutig):
    """winkel: vor dem Ausschalten, -180 bis 180 Grad. danach: was der Motor nach dem Einschalten meldet."""
    name = 'Zählung nach dem Einschalten'
    if ist != soll:
        return name, f'{_zaehlt(ist)} statt {_zaehlt(soll)}, {VERGESSEN}', 'schlecht'
    stellt_dar = {0: winkel % 360, 1: winkel}
    if eindeutig and abs(danach - stellt_dar[1 - soll]) <= GENAU:
        return name, f'{_zaehlt(1 - soll)}, obwohl {_zaehlt(soll)} gespeichert ist. Das muss Claude wissen', 'schlecht'
    if abs(danach - stellt_dar[soll]) > GENAU:
        return name, f'unklar: vorher {zahl(winkel)}°, jetzt {zahl(danach)}°. Hat sich der Abtrieb gedreht?', 'schlecht'
    if not eindeutig:
        return name, f'{_zaehlt(soll)} eingestellt, aber nicht nachgemessen', 'offen'
    return name, f'{_zaehlt(soll)}, nachgemessen bei {zahl(danach)}°', 'gut'


def _urteil_probe(gelenk, vorher, nachher):
    """Nach dem Speichern bekam der Motor die Grenze, die der Wächter vor jeder Freigabe schreibt.

    Ohne Strom muss sie wieder weg sein. Daran erkennt der Wächter einen Stromausfall (docs/treiber.md), und daran
    zeigt sich hier, dass der Motor zwischendurch wirklich stromlos war.
    """
    werk, jetzt = (_wert(werte, GRENZE) for werte in (vorher, nachher))
    if abs(jetzt - werk) > 0.01:
        return ('Momentgrenze', f'steht nach dem Einschalten noch auf {zahl(jetzt)} Nm. War der Motor wirklich stromlos? '
                'Wenn ja, merkt der Wächter keinen Stromausfall: vor der ersten Freigabe klären', 'schlecht')
    return 'Momentgrenze', f'nimmt {zahl(gelenk.grenze)} Nm an, ohne Strom gilt wieder der Werkswert', 'gut'


def _urteil_rest(paare, ausser=()):
    """paare: {Name: (vorher, nachher)}. Die Werte ab 0x2000 stehen in der Datei, ihre Nummern wechseln je Firmware."""
    andere = [f'{name} 0x{i:04X}'.strip() for name, (vorher, nachher) in paare.items() for i in vorher
              if i >= 0x7000 and i not in ausser and vorher[i] != nachher.get(i)]
    return ('Andere Einstellungen', 'geändert: ' + ', '.join(andere), 'offen') if andere else \
        ('Andere Einstellungen', 'unverändert', 'gut')


def _gesendet(bus):
    return {p.TYPE_NAMES[art]: anzahl for art, anzahl in bus.sperre.sent.items()}


def nummer(bus, gelenk, dialog, sichern, nachfragen=True):
    """Ein Motor am Tisch bekommt die Nummer seines Gelenks und zählt danach von -180 bis 180 Grad."""
    _ein_motor(bus, dialog, nachfragen)
    return _umstellen(bus, dialog, sichern, (gelenk.nummer, 1), gelenk, nachfragen)


def zurueck(bus, alt, dialog, sichern, nachfragen=True):
    """Nummer und Zählung aus der Datei eines früheren Laufs. Der alte Nullpunkt lässt sich nicht wiederholen."""
    _ein_motor(bus, dialog, nachfragen)
    if alt['kennung'] != f'{bus.kennung:016X}':
        raise Abbruch('Die Datei gehört zu einem anderen Motor. Nichts geändert.')
    return _umstellen(bus, dialog, sichern, tuple(alt['alt']), None, nachfragen)


# ---- nullpunkt ---------------------------------------------------------------------------------------------------

def _still(bus, gelenke, dialog):
    """Wartet, bis der Arm ruhig hängt. Liefert die Winkel der Motoren, Grad."""
    bis = time.monotonic() + GEDULD
    erst = {g.name: bus.winkel_von(g.nummer) for g in gelenke}
    while True:
        time.sleep(RUHE)
        jetzt = {g.name: bus.winkel_von(g.nummer) for g in gelenke}
        if all(abs(jetzt[g.name] - erst[g.name]) / g.getriebe <= 0.3 for g in gelenke):
            return jetzt
        erst = jetzt
        if time.monotonic() > bis:
            dialog.sagen('      Der Arm bewegt sich noch. Lass ihn ruhig hängen.')
            bis = time.monotonic() + GEDULD


def _wege(bus, alle, anfang):
    """Wie weit sich jeder Motor seit anfang gedreht hat, Grad am Motor, und das Gelenk mit dem weitesten Weg.

    Verglichen wird am Motor, nicht am Gelenk: Hebt jemand den Oberarm, pendelt J4 um denselben Winkel mit. Der Motor
    von J2 dreht dabei fünfmal so weit.
    """
    wege = {g.name: bus.winkel_von(g.nummer) - anfang[g.name] for g in alle}
    return wege, max(alle, key=lambda g: abs(wege[g.name]))


def _falscher(gelenk, anderer):
    return Abbruch(f'Gedreht hat sich Motor {anderer.nummer}, nicht Motor {gelenk.nummer}. Entweder hast du nicht '
                   f'{gelenk.name} bewegt, oder die Nummern sind vertauscht. Dann beide einzeln neu nummerieren.')


def _richtung(bus, gelenk, alle, dialog):
    """Die Person bewegt ein Gelenk. Prüft, ob es der richtige Motor ist, und liefert seinen Drehsinn, 1 oder -1."""
    text, sinn = BEWEGUNG[gelenk.name]
    erkannt, falsch = [], 0
    while True:
        anfang = _still(bus, alle, dialog)
        dialog.bewegen(f'  {gelenk.name}: {text}, mindestens {WEG:.0f}°.', gelenk)
        anderer, weg = _warte_auf_bewegung(bus, gelenk, alle, anfang, dialog)
        if anderer:
            falsch += 1
            if falsch == 2:
                raise _falscher(gelenk, anderer)
            dialog.sagen(f'      Gedreht hat sich Motor {anderer.nummer}, das wäre {anderer.name}. Lass den Arm wieder '
                         f'hängen. Noch einmal, nur {gelenk.name}:')
            continue
        erkannt.append(sinn if weg > 0 else -sinn)
        dialog.sagen(f'      Motor {gelenk.nummer} zählt {"plus" if erkannt[-1] > 0 else "minus"}. '
                     'Lass den Arm wieder hängen.')
        if erkannt == [gelenk.richtung] or erkannt[-2:] == [erkannt[-1]] * 2:
            return erkannt[-1]
        dialog.sagen('      ' + ('In motoren.yaml steht es andersherum.' if len(erkannt) == 1 else
                                 'Eben war es andersherum.') + ' Zur Sicherheit noch einmal:')


def _warte_auf_bewegung(bus, gelenk, alle, anfang, dialog):
    """(None, Weg), sobald sich das Gelenk weit genug gedreht hat. (Gelenk, Weg), wenn es ein anderes war."""
    falsch_seit, bis = None, time.monotonic() + GEDULD
    while True:
        wege, weitester = _wege(bus, alle, anfang)
        eigener, groesster = wege[gelenk.name], abs(wege[weitester.name])
        if weitester is gelenk and groesster / gelenk.getriebe >= WEG:
            return None, eigener
        if groesster < max(WEG, 3 * abs(eigener)):
            falsch_seit = None
        elif falsch_seit is None:
            falsch_seit = time.monotonic()
        elif time.monotonic() - falsch_seit > 4 * RUHE:
            return weitester, wege[weitester.name]
        if time.monotonic() > bis:
            dialog.sagen(f'      {gelenk.name} hat sich noch nicht genug bewegt.')
            bis = time.monotonic() + GEDULD


def _kamera_vorn(bus, gelenk, alle, hing, dialog):
    """J5 von innen genau nach vorn. Liefert den Drehsinn. hing: die Winkel der Motoren in der Nullstellung."""
    text, sinn = BEWEGUNG[gelenk.name]
    while True:
        dialog.bewegen(f'\n  {gelenk.name}: {text}.', gelenk)
        dialog.weiter('      Steht die Kamera genau vorn?')
        _still(bus, alle, dialog)
        wege, weitester = _wege(bus, alle, hing)
        weg = wege[gelenk.name]
        if weitester is not gelenk and abs(wege[weitester.name]) > 60:
            raise _falscher(gelenk, weitester)
        dialog.sagen(f'      {gelenk.name} hat sich um {zahl(abs(weg), 0)}° gedreht.')
        if abs(abs(weg) - 90) <= VORN:
            return sinn if weg > 0 else -sinn
        dialog.sagen('      Es sollen 90° sein. Stell nach.')


def nullpunkt(bus, gelenke, alle, dialog, sichern):
    """Am hängenden Arm: Zuordnung und Drehsinn prüfen, dann jeden dieser Motoren auf null setzen und speichern.

    alle: die sechs Gelenke dieses Arms. Auch wer nicht genullt wird, wird beobachtet, falls er antwortet.
    """
    dialog.sagen(VORHER_ARM)
    dialog.weiter('\nMotorstrom einschalten.')
    _allein(bus)
    da = _suchen(bus, dialog)
    anzahl, kennung = Counter(n for n, _ in da), dict(da)
    if doppelt := sorted(n for n, wie_oft in anzahl.items() if wie_oft > 1):
        raise Abbruch(f'Nummer {doppelt[0]} haben zwei Motoren. Beide einzeln neu nummerieren.')
    if fehlt := [f'{g.name} (Nummer {g.nummer})' for g in gelenke if g.nummer not in anzahl]:
        raise Abbruch(f'Es antwortet nicht: {", ".join(fehlt)}. Am Bus sind die Nummern '
                      f'{", ".join(map(str, sorted(anzahl)))}. Strom, Stecker und Nummern prüfen.')
    alle = [g for g in alle if g.nummer in anzahl]
    bus.nummer = gelenke[0].nummer
    bus.frist_anpassen()
    _haelt_noch(bus, alle)
    vorher = {}
    for g in gelenke:
        bus.nummer = g.nummer
        vorher[g.name] = werte = _aufnehmen(bus, g)
        if _typ(werte) not in (g.typ, None):
            raise Abbruch(f'Motor {g.nummer} ist ein {_typ(werte)}, {g.name} braucht einen {g.typ}.')
        if _wert(werte, ZAEHLUNG) != 1:
            raise Abbruch(f'Motor {g.nummer} zählt noch von 0 bis 360°. Erst „nummer {g.name}“ ausführen.')
    for g in alle:                          # auch die übrigen dürfen beim Bewegen keine Kraft haben
        bus.nummer = g.nummer
        bus.zustand()
    ergebnis = {'motoren': {g.name: {'nummer': g.nummer, 'kennung': f'{kennung[g.nummer]:016X}'} for g in gelenke},
                'vorher': vorher, 'winkel_am_anfang': _still(bus, alle, dialog), 'zeilen': []}
    sichern(ergebnis)

    j5 = next((g for g in gelenke if g.name == 'J5'), None)
    haengend = [g for g in gelenke if g is not j5]
    if haengend:
        dialog.sagen('\nWelcher Motor gehört wohin? Beweg den Arm so, wie es da steht, und halt ihn, bis das Programm '
                     'antwortet. Drücken musst du nichts.')
    richtung = {g.name: _richtung(bus, g, alle, dialog) for g in haengend}
    dialog.weiter('\n' + NULLSTELLUNG)
    hing = _still(bus, alle, dialog)
    for g in haengend:
        _null_setzen(bus, g, dialog)
        hing[g.name] = 0.0
    if j5:
        richtung[j5.name] = _kamera_vorn(bus, j5, alle, hing, dialog)
        _null_setzen(bus, j5, dialog)

    davor = {}
    for g in gelenke:
        davor[g.name] = bus.winkel_von(g.nummer)
        bus.schreiben(GRENZE, g.grenze)                 # die Probe, siehe _urteil_probe
    gefunden = _aus_und_ein(bus, dialog, 'Den Motorstrom', {kennung[g.nummer]: (g.nummer,) for g in gelenke},
                            ' Fass den Arm nicht an.')
    danach = {g.name: bus.winkel_von(gefunden[kennung[g.nummer]]) for g in gelenke}
    nachher = {}
    for g in gelenke:
        bus.nummer = g.nummer
        nachher[g.name] = bus.einstellungen(sorted(vorher[g.name]))
    ergebnis.update(richtung=richtung, winkel_vor_dem_ausschalten=davor, winkel_nach_dem_einschalten=danach,
                    nachher=nachher, gesendet=_gesendet(bus))
    ergebnis['zeilen'] = [_urteil_null(g, davor[g.name], danach[g.name], richtung[g.name],
                                       _wert(nachher[g.name], GRENZE) != g.grenze) for g in gelenke]
    anders = [f'arm_{g.name.lower()} {richtung[g.name]}' for g in gelenke if richtung[g.name] != g.richtung]
    ergebnis['zeilen'] += [
        ('Drehrichtung', 'in motoren.yaml ändern (direction): ' + ', '.join(anders), 'offen') if anders else
        ('Drehrichtung', 'wie in motoren.yaml', 'gut'),
        _urteil_rest({g.name: (vorher[g.name], nachher[g.name]) for g in gelenke})]
    sichern(ergebnis)
    return ergebnis


def _null_setzen(bus, gelenk, dialog):
    bus.nummer = gelenk.nummer
    bus.nullen()
    bus.speichern()
    dialog.sagen(f'      {gelenk.name} ist auf null gesetzt und gespeichert.')


def _urteil_null(gelenk, davor, danach, richtung, stromlos):
    if not stromlos:
        return gelenk.name, f'Motor {gelenk.nummer} war nicht stromlos, also ist nichts bewiesen. Noch einmal', 'schlecht'
    if abs(danach - davor) / gelenk.getriebe > GENAU:
        return (gelenk.name, f'Motor {gelenk.nummer} meldet {zahl(danach)}° statt {zahl(davor)}°. Hat sich der Arm '
                f'bewegt? Wenn nicht: {VERGESSEN}', 'schlecht')
    steht = richtung * danach / gelenk.getriebe + gelenk.null
    return gelenk.name, f'meldet {zahl(steht)}°, Motor {gelenk.nummer} zählt {"plus" if richtung > 0 else "minus"}', 'gut'


# ---- pruefen -----------------------------------------------------------------------------------------------------

def pruefen(leser, gelenke, dialog, sichern):
    """Liest nur: jeden Motor am Bus mit Nummer, Typ, Zählung und Winkel. leser: motor.Motor mit der Lesesperre."""
    da = leser.suchen()
    if not da:
        raise Abbruch(m.STUMM)
    zeilen = []
    for nummer, kennung in sorted(da):
        leser.nummer = nummer
        werte, winkel = leser.alles((GRENZE, ZAEHLUNG)), leser.winkel()
        typ = _typ(werte) if GRENZE in werte else None
        sta = _wert(werte, ZAEHLUNG) if ZAEHLUNG in werte else None
        text = f'{typ or "Typ unklar"}, Kennung {kennung:016X}, zählt {_zaehlt(sta)}'
        g = next((g for g in gelenke if g.nummer == nummer), None)
        if g is None:
            zeilen.append((f'Nummer {nummer}', f'{text}, gehört noch zu keinem Gelenk', 'offen'))
            continue
        gut = sta == 1 and typ in (g.typ, None)
        steht = g.richtung * winkel / g.getriebe + g.null
        zeilen.append((f'{g.name}, Nummer {nummer}', f'{text}, meldet {zahl(steht)}°' if gut else
                       f'{text}. {g.name} braucht einen {g.typ}, der {_zaehlt(1)} zählt', 'gut' if gut else 'schlecht'))
    ergebnis = {'zeilen': zeilen, 'gesendet': {p.TYPE_NAMES[t]: n for t, n in leser.sperre.sent.items()}}
    sichern(ergebnis)
    return ergebnis
