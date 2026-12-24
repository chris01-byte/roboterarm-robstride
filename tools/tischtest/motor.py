"""Ein RobStride-Motor am Tisch, nur gelesen (Meilenstein A2). Ohne ROS.

Das Programm stellt zwei Arten von Fragen: „Wer bist du?“ (Typ 0) und „Welchen Wert hat …?“ (Typ 17). Jede
Nachricht läuft durch ReadOnlyGate, das alles andere ablehnt. Gedreht wird von Hand.

Die Nummern der Werte ab 0x2000 und 0x3000 stehen in der Parametertabelle der Handbücher und wechseln je nach
Firmware. Deshalb liest das Programm den ganzen Bereich mit, hebt die Rohbytes auf und erkennt den Encoder vor dem
Getriebe daran, wie schnell sein Wert läuft.
"""
import cmath
import itertools
import math
import statistics
import struct
import threading
import time
from fractions import Fraction

from roboterarm_robstride import protocol as p
from roboterarm_robstride import usb_board
from roboterarm_robstride.anschluss import AnschlussFehler
from roboterarm_robstride.bruecke import Bruecke
from roboterarm_robstride.reader import ReadOnlyGate

ABSENDER = 252                              # wie reader_host_id in motoren.yaml
UEBERSETZUNG = {'RS02': 7.75, 'RS00': 10.0}  # Motor zu Abtrieb
BEREICHE = (range(0x2000, 0x2030), range(0x3000, 0x3050), range(0x7005, 0x7030))
ZEROSTA, MCU_TEMP, MOTOR_TEMP, TAB_WINKEL, TAB_FEHLER = 0x7029, 0x3005, 0x3006, 0x3016, 0x3022

# Halte: am Zeiger gedrehter Winkel seit dem ersten Halt, Grad
MIT_STROM = (0, 10, 90, 180, 270, 360, 720, 1080, 1440, 0)
NACH_PAUSE = (0, 90, 270, 360, 720)
ZEIGER_GENAU = 4.0                          # so weit dürfen Zeiger und Motor auseinanderliegen, Grad
ANLAUF = 1.0                                # nach dem Einschalten noch warten, s
TAKT = 0.4                                  # Pause zwischen zwei Fragen, ob der Motor da ist, s

# Dauerlast wie am ganzen Arm, über dieselbe Brücke: alle 10 ms sechs Nachrichten, für jeden Motor eine. Am Tisch gehen
# alle sechs an den einen Motor, so zeigt sich jede, die fehlt.
LAST_S = 20.0
LAST_JE_TAKT, LAST_TAKT = 6, 0.01
LAST_VERLUST = 0.001                        # so viele Antworten dürfen fehlen, Anteil. Der nächste Sollwert kommt nach 10 ms
LAST_LUECKE = 50.0                          # so lange darf keine kommen, ms. In der Fahrt ruckt der Arm sonst spürbar
PAARE = 100                                 # Fragen zu zweit je Abstand


class KeineAntwort(Exception):
    pass


def f32(roh):
    return struct.unpack('<f', roh)[0]


def zahl(x, stellen=1):
    return f'{x:.{stellen}f}'.replace('.', ',')


def rest(grad):
    """Auf -180 bis 180 Grad gebracht."""
    return (grad + 180.0) % 360.0 - 180.0


class Motor:
    """Ein Motor am RobStride-Board. Kann nur fragen."""

    def __init__(self, oeffnen, frist=0.1, absender=ABSENDER, sperre=ReadOnlyGate):
        self.oeffnen, self.frist, self.absender = oeffnen, frist, absender
        self.nummer = self.kennung = None
        self.unverlangt = {}                # Nachrichten, nach denen niemand gefragt hat: Typ -> Daten
        self.weiter = self._zur_leitung     # wohin es hinter der Sperre geht
        self.sperre = sperre(lambda rahmen: self.weiter(rahmen))
        self.anschluss, self.entpacker = oeffnen(), usb_board.Unpacker()

    def _zur_leitung(self, rahmen):
        self.anschluss.senden(usb_board.pack(rahmen))

    def neu_verbinden(self):
        self.anschluss.schliessen()
        self.anschluss, self.entpacker = self.oeffnen(), usb_board.Unpacker()

    def sicher(self, frage):
        """Das Ergebnis von frage(). None, wenn die Verbindung weg ist; dann wird sie neu gesucht."""
        try:
            return frage()
        except AnschlussFehler:
            try:
                time.sleep(0.5)
                self.neu_verbinden()
            except AnschlussFehler:
                pass
            return None

    def _rahmen(self, frist):
        ende = time.monotonic() + frist
        while (bleibt := ende - time.monotonic()) > 0:
            yield from self.entpacker.feed(self.anschluss.lesen(bleibt))

    def _kennungen(self, frist):
        """Antworten auf „Wer bist du?“. Laut Handbuch gehen sie an 0xFE; hier zählt nur, dass sie ein Motor schickt."""
        return {(r.area & 0xFF, int.from_bytes(r.data, 'little')) for r in self._rahmen(frist)
                if r.type == p.TYPE_GET_ID and r.area & 0xFF != self.absender}

    def suchen(self, nummern=range(128), pause=0.004):
        """Fragt jede CAN-Nummer nach ihrer Kennung: {(Nummer, Kennung)}."""
        da = set()
        for nummer in nummern:
            self.sperre.send(p.make_get_id(nummer, self.absender))
            da |= self._kennungen(pause)
        return da | self._kennungen(self.frist)

    def antwortet(self):
        return any(self.suchen([self.nummer]))

    def fragen(self, index, versuche=3):
        """Die vier Rohbytes eines Werts. None: Der Motor kennt ihn nicht. KeineAntwort: Er schweigt."""
        for _ in range(versuche):
            self.sperre.send(p.make_read_param(self.nummer, self.absender, index))
            for r in self._rahmen(self.frist):
                if r.type == p.TYPE_READ_PARAM and r.destination == self.absender and r.area & 0xFF == self.nummer:
                    if r.data[:2] == struct.pack('<H', index):
                        return None if r.area >> 8 else r.data[4:]
                elif r.type != p.TYPE_GET_ID:
                    self.unverlangt[r.type] = r.data.hex()
        raise KeineAntwort(f'0x{index:04X}')

    def winkel(self):
        return math.degrees(f32(self.fragen(p.PARAM_MECH_POS)))

    def alles(self, indizes=None):
        """Rohbytes aller Werte, die der Motor herausgibt: {Nummer: Bytes}."""
        werte = {}
        for index in indizes or [i for bereich in BEREICHE for i in bereich]:
            try:
                roh = self.fragen(index, versuche=2)
            except KeineAntwort:
                roh = None
            if roh is not None:
                werte[index] = roh
        return werte

    def antwortzeit(self, anzahl=200):
        """Zeit von Frage bis Antwort, ms, und wie viele Fragen ohne Antwort blieben."""
        zeiten = []
        for _ in range(anzahl):
            t = time.monotonic()
            try:
                self.fragen(p.PARAM_MECH_POS, versuche=1)
                zeiten.append((time.monotonic() - t) * 1000)
            except KeineAntwort:
                pass
        if not zeiten:
            raise KeineAntwort('Winkel')
        zeiten.sort()
        return {'meist': statistics.median(zeiten), 'fast_immer': zeiten[int(0.99 * len(zeiten))],
                'hoechstens': zeiten[-1], 'verloren': anzahl - len(zeiten)}

    def zusammen(self, rahmen):
        """Mehrere Nachrichten lückenlos hintereinander. Jede läuft einzeln durch die Sperre."""
        stapel = []
        self.weiter = stapel.append
        try:
            for r in rahmen:
                self.sperre.send(r)
        finally:
            self.weiter = self._zur_leitung
        self.anschluss.senden(b''.join(usb_board.pack(r) for r in stapel))

    def _frage(self, index):
        return p.make_read_param(self.nummer, self.absender, index)

    def _leere(self, anzahl):
        """Fragen an Nummern, an denen kein Motor hängt."""
        nummern = [n for n in range(1, 127) if n != self.nummer][:anzahl]
        return [p.make_read_param(n, self.absender, p.PARAM_MECH_POS) for n in nummern]

    def _welche(self, rahmen):
        """Die Nummern der Werte, die dieser Motor darin meldet."""
        return [int.from_bytes(r.data[:2], 'little') for r in rahmen
                if r.type == p.TYPE_READ_PARAM and r.area & 0xFF == self.nummer]

    def dauerlast(self, indizes, sekunden):
        """Alle 10 ms sechs Fragen über die Brücke, jede nach einem anderen Wert, daran ist ihre Antwort zu erkennen."""
        bruecke, laeuft = Bruecke(lambda: self.anschluss, lambda *_: None), [True]     # sie lässt nur Fragen durch
        gefragt = {i: [] for i in indizes}              # Wert: [(Takt, wann)]
        gemeldet = {i: [] for i in indizes}             # Wert: [wann]

        def lesen():
            for index in self._welche(bruecke.empfangen(0.02)):
                if index in gemeldet:
                    gemeldet[index].append(time.monotonic())

        def schleife(schritt):
            while laeuft[0]:
                schritt()
        lesen()                                         # verbindet
        faeden = [threading.Thread(target=schleife, args=(s,), daemon=True)
                  for s in (lesen, lambda: bruecke.weitergeben(0.02))]
        self.weiter = bruecke.senden
        for faden in faeden:
            faden.start()
        try:
            reihe, takte = itertools.cycle(indizes), round(sekunden / LAST_TAKT)
            anfang = time.monotonic()
            for nr in range(takte):
                for index in itertools.islice(reihe, LAST_JE_TAKT):
                    gefragt[index].append((nr, time.monotonic()))
                    self.sperre.send(self._frage(index))
                time.sleep(max(0.0, anfang + (nr + 1) * LAST_TAKT - time.monotonic()))
            time.sleep(self.frist)
        finally:
            self.weiter, laeuft[0] = self._zur_leitung, False
            for faden in faeden:
                faden.join(1.0)
        return self._last_auswerten(gefragt, gemeldet, takte)

    @staticmethod
    def _last_auswerten(gefragt, gemeldet, takte):
        """Zu jeder Frage die Antwort, die vor der nächsten Frage nach demselben Wert kam."""
        start, ende, da, wann = {}, {}, 0, []
        for index, fragen in gefragt.items():
            antworten = sorted(gemeldet[index])
            for (nr, um), (_, dann) in zip(fragen, fragen[1:] + [(None, float('inf'))]):
                start[nr] = min(um, start.get(nr, um))
                treffer = next((a for a in antworten if um <= a < dann), None)
                ende.setdefault(nr, []).append(treffer)
                if treffer is not None:
                    da += 1
                    wann.append(treffer)
        wann.sort()
        dauer = sorted(1000 * (max(a) - start[nr]) for nr, a in ende.items() if None not in a)
        return {'gefragt': takte * LAST_JE_TAKT, 'beantwortet': da, 'takte': takte, 'ganze_takte': len(dauer),
                'takt_meist': statistics.median(dauer) if dauer else None,
                'takt_fast_immer': dauer[int(0.99 * len(dauer))] if dauer else None,
                'takt_hoechstens': dauer[-1] if dauer else None,
                'luecke': 1000 * max((b - a for a, b in zip(wann, wann[1:])), default=0.0) if wann else None}

    def paare(self, indizes, dazwischen, anzahl):
        """Zwei Fragen an den Motor, dazwischen so viele Nachrichten an leere Nummern. Zählt, was er beantwortet."""
        reihe, leere = itertools.cycle(indizes), self._leere(dazwischen)
        gezaehlt = {'beide': 0, 'nur_erste': 0, 'nur_zweite': 0, 'keine': 0}
        for _ in range(anzahl):
            eins, zwei, da = next(reihe), next(reihe), set()
            self.zusammen([self._frage(eins), *leere, self._frage(zwei)])
            for r in self._rahmen(0.02):
                da |= {*self._welche([r])} & {eins, zwei}
                if len(da) == 2:
                    break
            gezaehlt['beide' if len(da) == 2 else 'nur_erste' if eins in da else 'nur_zweite' if da else 'keine'] += 1
            time.sleep(0.002)               # das nächste Paar soll dieses nicht mehr stören
        return gezaehlt

    def frist_anpassen(self):
        """Misst die Antwortzeit und wartet danach nur noch dreimal so lange wie nötig."""
        zeit = self.antwortzeit()
        self.frist = min(0.1, max(0.02, 3 * zeit['fast_immer'] / 1000))
        return zeit

    def halt(self, name, soll, indizes, anzahl=12):
        """Winkel im Stillstand und alle Rohwerte. None, wenn sich der Abtrieb dabei bewegt."""
        anfang, weg = self.winkel(), [0.0]
        for _ in range(anzahl):
            time.sleep(0.05 * TAKT)
            weg.append(rest(self.winkel() - anfang))
        roh = self.alles(indizes)
        weg.append(rest(self.winkel() - anfang))
        if max(weg) - min(weg) > 0.5:
            return None
        return {'halt': name, 'soll': soll, 'winkel': anfang + statistics.fmean(weg),
                'streuung': max(weg) - min(weg), 'roh': roh}


# ---- Auswertung ------------------------------------------------------------------------------------------------

def _lesarten(roh):
    """Mögliche Deutungen von vier Rohbytes als Encoderwert, in Umdrehungen."""
    zahl = struct.unpack('<H', roh[:2])[0]
    for bits in (12, 14, 15, 16):
        if zahl < 1 << bits:
            yield f'{bits} Bit', zahl / (1 << bits)
    if math.isfinite(f32(roh)):
        yield 'rad', f32(roh) / math.tau


def _mitte(phasen):
    """Mittlere Phase und größte Abweichung davon, in Umdrehungen."""
    summe = sum(cmath.exp(1j * math.tau * x) for x in phasen)
    mitte = cmath.phase(summe) / math.tau
    return mitte, max(abs((x - mitte + 0.5) % 1.0 - 0.5) for x in phasen)


def schnelle_encoder(halte, gedreht, uebersetzung, genau=1.5):
    """Rohwerte, die mit der Drehzahl des Motors vor dem Getriebe laufen. Der beste zuerst.

    gedreht: Winkel am Abtrieb je Halt, Grad. genau: erlaubte Abweichung am Abtrieb, Grad.
    """
    treffer = []
    for index in set.intersection(*(set(h['roh']) for h in halte)):
        lesarten = [dict(_lesarten(h['roh'][index])) for h in halte]
        for art in set.intersection(*(set(x) for x in lesarten)):
            for sinn in (1, -1):
                k = sinn * uebersetzung
                mitte, weit = _mitte([x[art] - k * g / 360.0 for x, g in zip(lesarten, gedreht)])
                if weit * 360.0 / uebersetzung <= genau:
                    treffer.append({'index': index, 'art': art, 'faktor': k, 'versatz': mitte,
                                    'abweichung': weit * 360.0 / uebersetzung})
    return sorted(treffer, key=lambda t: t['abweichung'])


def umdrehung_erkennen(halt, treffer, gedreht):
    """Nonius: Aus Abtriebswinkel und schnellem Encoder die ganze Umdrehung. (erkannt, wahr), je modulo Periode."""
    periode = Fraction(abs(treffer['faktor'])).limit_denominator(16).denominator
    wert = dict(_lesarten(halt['roh'][treffer['index']])).get(treffer['art'])
    if wert is None:
        return None
    voll, winkel = divmod(gedreht, 360.0)

    def weit(n):
        x = wert - treffer['faktor'] * (n + winkel / 360.0) - treffer['versatz']
        return abs((x + 0.5) % 1.0 - 0.5)
    return min(range(periode), key=weit), int(voll) % periode


def auswerten(modell, grund, mit_strom, nach_pause):
    """Die Antworten auf die Fragen aus dem Prüfprotokoll: [(Frage, Antwort, 'gut', 'schlecht' oder 'offen')]."""
    zeilen = []

    def zeile(frage, antwort, urteil):
        zeilen.append((frage, antwort, urteil))
    w = [h['winkel'] for h in mit_strom]
    sinn = 1 if rest(w[2] - w[0]) > 0 else -1
    abw = [rest(sinn * (x - w[0]) - h['soll']) for x, h in zip(w, mit_strom)]
    gedreht = [h['soll'] + a for h, a in zip(mit_strom, abw)]
    weit = max(map(abs, abw))
    zeile('Stimmt der Winkel am Abtrieb?', f'ja, höchstens {zahl(weit)}° neben dem Zeiger' if weit <= ZEIGER_GENAU else f'nein, {zahl(weit)}° neben dem Zeiger',
          'gut' if weit <= ZEIGER_GENAU else 'schlecht')
    zeile('Welche Drehrichtung zählt plus?', ('gegen den' if sinn > 0 else 'im') + ' Uhrzeigersinn', 'gut')
    gezaehlt = [round((sinn * (x - w[0]) - g) / 360.0) for x, g in zip(w, gedreht)]
    zeile('Zählt er mit Strom ganze Umdrehungen mit?',
          'ja, über vier Umdrehungen' if not any(gezaehlt) else
          'nein, er springt bei ' + ', '.join(f'{h["soll"]}°' for h, n in zip(mit_strom, gezaehlt) if n),
          'gut' if not any(gezaehlt) else 'offen')

    if nach_pause:
        e = [h['winkel'] for h in nach_pause]
        vorher = rest(e[0] - w[-1])
        abw_e = [rest(sinn * (x - e[0]) - h['soll']) for x, h in zip(e, nach_pause)]
        weit = max(map(abs, abw_e))
        kennt = weit <= ZEIGER_GENAU and abs(vorher) <= ZEIGER_GENAU
        zeile('Kennt er seinen Winkel nach dem Einschalten?',
              f'{"ja" if kennt else "nein"}, höchstens {zahl(weit)}° neben dem Zeiger, '
              f'vor und nach der Pause {zahl(abs(vorher), 2)}° Unterschied', 'gut' if kennt else 'schlecht')
        voll = [round((sinn * (x - e[0]) - h['soll'] - a) / 360.0) + h['soll'] // 360
                for x, h, a in zip(e, nach_pause, abw_e)][-2:]
        zeile('Vergisst er ohne Strom ganze Umdrehungen?',
              'nein, er zählt sie auch ohne Strom' if voll == [1, 2] else 'ja', 'gut')
        schalter = f' (zero_sta {grund[ZEROSTA][0]})' if ZEROSTA in grund else ''
        bereich = '0 bis 360°' if max(e) > 180.5 else '-180 bis 180°' if min(e) < -0.5 else 'unklar'
        zeile('Wie zählt er nach dem Einschalten?', bereich + schalter +
              ('. Der Arm braucht -180 bis 180°, das stellen wir später um' if bereich.startswith('0') else ''),
              'gut' if bereich.startswith('-') else 'offen')

    treffer = schnelle_encoder(mit_strom, gedreht, UEBERSETZUNG[modell])
    if treffer:
        t = treffer[0]
        zeile('Ist der Encoder vor dem Getriebe lesbar?',
              'ja: ' + ', '.join(sorted({f'0x{x["index"]:04X} ({x["art"]})' for x in treffer})) +
              f', läuft {zahl(abs(t["faktor"]), 2)}-mal so schnell wie der Abtrieb', 'gut')
        if nach_pause and Fraction(abs(t['faktor'])).limit_denominator(16).denominator > 1:
            erkannt = [umdrehung_erkennen(h, t, gedreht[-1] + rest(sinn * (h['winkel'] - w[-1]) - h['soll']) + h['soll'])
                       for h in nach_pause]
            richtig = sum(x is not None and x[0] == x[1] for x in erkannt)
            zeile('Erkennt der Nonius die Umdrehung nach dem Einschalten?', f'{richtig} von {len(erkannt)} Halten richtig',
                  'gut' if richtig == len(erkannt) else 'schlecht')
    else:
        zeile('Ist der Encoder vor dem Getriebe lesbar?', 'nicht über die Leseanfrage', 'offen')

    tabelle = TAB_WINKEL in mit_strom[0]['roh'] and \
        abs(math.degrees(f32(mit_strom[0]['roh'][TAB_WINKEL])) - w[0]) < 0.5
    if tabelle and TAB_FEHLER in grund:
        fehler = [struct.unpack('<I', h['roh'][TAB_FEHLER])[0] for h in mit_strom + nach_pause if TAB_FEHLER in h['roh']]
        zeile('Meldet der Motor Fehler?', 'nein' if not any(fehler) else f'ja: 0x{max(fehler):08X}',
              'gut' if not any(fehler) else 'schlecht')
    else:
        zeile('Meldet der Motor Fehler?', 'nicht über die Leseanfrage', 'offen')
    return zeilen


def grundwerte(modell, grund):
    """Die Werte aus dem ersten Durchgang in Klartext: [(Name, Text, 'gut', 'schlecht' oder 'offen')]."""
    spitze = p.PROFILES[modell].torque
    zeilen = []

    def zeile(index, name, text, gut):
        if index in grund:
            wert = p.param_unpack(index, grund[index]) if index in p.PARAMS else \
                struct.unpack('<h', grund[index][:2])[0] / 10.0
            zeilen.append((name, text(wert), 'gut' if gut(wert) else 'offen'))
    zeile(p.PARAM_MECH_POS, 'Winkel beim Start', lambda v: f'{zahl(math.degrees(v), 2)}°', lambda v: True)
    zeile(p.PARAM_VBUS, 'Spannung am Motor', lambda v: f'{zahl(v)} V', lambda v: 22 <= v <= 60)
    zeile(p.PARAM_LIMIT_TORQUE, 'Momentgrenze ab Werk', lambda v: f'{zahl(v)} Nm (erwartet {spitze:g})',
          lambda v: abs(v - spitze) < 0.1)
    zeile(p.PARAM_CAN_TIMEOUT, 'Halt bei Funkstille ab Werk', lambda v: 'aus' if v == 0 else f'{v} Takte', lambda v: v == 0)
    if TAB_WINKEL in grund and p.PARAM_MECH_POS in grund and \
            abs(math.degrees(f32(grund[TAB_WINKEL]) - f32(grund[p.PARAM_MECH_POS]))) < 0.5:
        zeile(MOTOR_TEMP, 'Motortemperatur', lambda v: f'{v:.0f} °C', lambda v: 0 < v < 60)
        zeile(MCU_TEMP, 'Temperatur der Elektronik', lambda v: f'{v:.0f} °C', lambda v: 0 < v < 70)
    return zeilen


def last_zeile(last):
    frage = 'Schafft das Board die Last von sechs Motoren?'
    fehlen = last['gefragt'] - last['beantwortet']
    if not last['ganze_takte']:
        return frage, f'nein: {fehlen} von {last["gefragt"]} Antworten fehlen', 'schlecht'
    takt = f'Sechs Nachrichten samt Antworten brauchen meist {zahl(last["takt_meist"])} ms, fast immer unter ' \
           f'{zahl(last["takt_fast_immer"])} ms, höchstens {zahl(last["takt_hoechstens"])} ms. ' \
           f'Zeit sind {1000 * LAST_TAKT:.0f} ms'
    if fehlen > LAST_VERLUST * last['gefragt'] or last['luecke'] > LAST_LUECKE:
        return frage, f'nein: {fehlen} von {last["gefragt"]} Antworten fehlen, längste Pause {zahl(last["luecke"])} ms. ' \
                      + takt, 'schlecht'
    if last['takt_fast_immer'] > 1000 * LAST_TAKT:
        return frage, 'an diesem Rechner zu langsam. ' + takt, 'offen'
    return frage, f'ja: {last["gefragt"]} Nachrichten, ' + (f'{fehlen} ohne Antwort. ' if fehlen else 'alle beantwortet. ') \
        + takt, 'gut'


def gleichzeitig_zeile(paare):
    """paare: was ankam, wenn 0, 1, 2 ... Nachrichten zwischen zwei Fragen an den Motor lagen."""
    frage = 'Empfängt das Board, während es antwortet?'
    verloren = [1000 * (n + 1) * usb_board.FRAME_S for n, x in enumerate(paare) if x['beide'] < 0.99 * sum(x.values())]
    if not verloren:
        return frage, 'ja', 'gut'
    abstand = zahl(verloren[0]) + (f' bis {zahl(verloren[-1])}' if len(verloren) > 1 else '')
    return frage, f'nein: Von zwei Nachrichten im Abstand von {abstand} ms geht eine verloren. Die Brücke wartet ' \
                  'deshalb auf die Antworten', 'offen'


# ---- Ablauf ----------------------------------------------------------------------------------------------------

VORHER = '''Vor dem Einschalten:
  - Der Motor ist fest eingespannt. Am Abtrieb steckt nur der Zeiger.
  - Das Netzteil steht auf etwa 26 V (erlaubt sind 24 bis 30 V) und 0,5 A. Die Polarität am Motorstecker ist gemessen.
  - Am Board ist Schalter 1 aus und Schalter 2 an. GND vom Board liegt an Minus vom Netzteil.
  - Das RobStride-Programm ist geschlossen. Am Board hängt nur dieser eine Motor.
Bewegt sich der Motor von selbst, schalte das Netzteil aus.'''

STUMM = '''Der Motor antwortet nicht. Prüf der Reihe nach:
  - Ist das Netzteil an? Am Motor blinkt dann die blaue Anzeige.
  - Sind CAN_H und CAN_L richtig herum? CAN_L vom Board an Pin 3, CAN_H an Pin 4 des Motors.
  - Liegt GND vom Board an Minus vom Netzteil?
  - Ist am Board Schalter 1 aus und Schalter 2 an?
  - Zieh das USB-Kabel des Boards kurz ab und steck es wieder ein.'''


def zeigertext(soll, vorher):
    """Was die Person am Zeiger tun soll."""
    ziel, weiter = f'auf {soll % 360}°', soll - (vorher or 0)
    if vorher is not None and weiter == 0:
        return f'Zeiger bleibt {ziel}'
    if weiter <= -360:
        return f'{-weiter // 360} ganze Umdrehungen ZURÜCK, Zeiger wieder {ziel}'
    if weiter == 360:
        return f'Noch eine ganze Umdrehung, Zeiger wieder {ziel}'
    return f'Zeiger {ziel}' + (', eine Umdrehung ist voll' if soll and soll % 360 == 0 else '')


def _messen(motor, dialog, name, soll, indizes, abweichung):
    """Misst einen Halt. Passt der Winkel nicht zum Zeiger, fragt es nach."""
    while True:
        h = motor.halt(name, soll, indizes)
        if h is None:
            dialog.sagen('      Der Abtrieb bewegt sich noch. Lass ihn los.')
            continue
        ab = abs(abweichung(h['winkel']))
        if ab <= ZEIGER_GENAU:
            dialog.sagen(f'      Der Motor meldet {zahl(h["winkel"])}°' + ('.' if name == 'D1' else f', passt auf {zahl(ab)}°.'))
            return h
        dialog.sagen(f'      Der Motor meldet {zahl(h["winkel"])}°, das liegt {zahl(ab, 0)}° neben dem Zeiger.')
        if dialog.frage('      Zeiger nachstellen und noch einmal messen (n) oder so übernehmen (u)?', 'nu') == 'u':
            return h


def _warte(motor, dialog, da, geduld=30.0):
    """Wartet, bis der Motor antwortet (da) oder schweigt. Wird das USB-Kabel neu gesteckt, geht es weiter."""
    bis, folge = time.monotonic() + geduld, 0
    while folge < 3:
        antwort = bool(motor.sicher(motor.antwortet))
        folge = folge + 1 if antwort == da else 0
        if time.monotonic() > bis:
            dialog.sagen(STUMM if da else '      Der Motor antwortet noch. Ist das Netzteil aus?')
            bis = time.monotonic() + geduld
        time.sleep(TAKT)


def ablauf(motor, modell, dialog, sichern, kurz=False, nur_last=False):
    """Der ganze Test. sichern(ergebnis) schreibt den Zwischenstand. kurz: ohne Rückfragen und ohne Drehen. nur_last:
    kurz und nur die Dauerlast."""
    kurz = kurz or nur_last
    if not kurz:
        dialog.sagen(VORHER)
        dialog.weiter('\nNetzteil einschalten.')
    while not (da := motor.suchen()):
        if kurz:
            raise AnschlussFehler(STUMM)
        dialog.sagen(STUMM)
        dialog.weiter('Dann noch einmal suchen.')
        motor.neu_verbinden()
    if len(da) > 1:
        raise AnschlussFehler(f'Es antworten {len(da)} Motoren. Lass nur einen am Board und starte neu.')
    (motor.nummer, motor.kennung), = da
    dialog.sagen(f'\nMotor gefunden: CAN-Nummer {motor.nummer}, Kennung {motor.kennung:016X}')
    zeit = motor.frist_anpassen()
    dialog.sagen(f'Antwortzeit: meist {zahl(zeit["meist"])} ms, höchstens {zahl(zeit["hoechstens"])} ms')
    if not nur_last:
        dialog.sagen('Ich lese alle Werte, das dauert bis zu 20 Sekunden.')
    grund = motor.alles(BEREICHE[-1] if nur_last else None)
    indizes = sorted(grund)
    ergebnis = {'modell': modell, 'can_nummer': motor.nummer, 'kennung': f'{motor.kennung:016X}', 'antwortzeit_ms': zeit,
                'grund': grund, 'mit_strom': [], 'nach_pause': [], 'zeilen': grundwerte(modell, grund)}
    dialog.sagen(f'{len(grund)} Werte lesbar')
    if len(indizes) >= LAST_JE_TAKT:
        dialog.sagen(f'Dauerlast: {LAST_S:.0f} Sekunden lang so viele Nachrichten wie für sechs Motoren.')
        ergebnis['dauerlast'] = motor.dauerlast(indizes, LAST_S)
        dialog.sagen('Jetzt je zwei Fragen kurz hintereinander, mit wachsendem Abstand.')
        ergebnis['paare'] = [motor.paare(indizes, n, PAARE) for n in range(LAST_JE_TAKT)]
        ergebnis['zeilen'] += [last_zeile(ergebnis['dauerlast']), gleichzeitig_zeile(ergebnis['paare'])]
    if kurz:
        return _fertig(motor, ergebnis, sichern)
    for name, text, urteil in ergebnis['zeilen']:
        dialog.sagen(f'{name}{"" if name.endswith("?") else ":"} {text}' +
                     ('' if urteil == 'gut' else '  (anders als erwartet)'))

    dialog.sagen('\nTeil 1 von 2: drehen mit Strom. Dreh langsam und immer GEGEN den Uhrzeigersinn, '
                 'von vorn auf den Abtrieb gesehen.')
    halte, vorher = ergebnis['mit_strom'], None
    for nr, soll in enumerate(MIT_STROM, 1):
        dialog.drehen(f'{nr:2d}/{len(MIT_STROM)}  {zeigertext(soll, vorher)}.', soll)

        def ab(winkel):
            # die Richtung steht erst ab dem Halt bei 90 Grad fest
            weg = winkel - halte[0]['winkel'] if halte else 0.0
            if len(halte) < 3:
                return min((rest(weg - soll), rest(-weg - soll)), key=abs)
            sinn = 1 if rest(halte[2]['winkel'] - halte[0]['winkel']) > 0 else -1
            return rest(sinn * weg - soll)
        halte.append(_messen(motor, dialog, f'D{nr}', soll, indizes, ab))
        vorher = soll
    sinn = 1 if rest(halte[2]['winkel'] - halte[0]['winkel']) > 0 else -1
    sichern(ergebnis)

    dialog.sagen('\nTeil 2 von 2: Strom aus, drehen, Strom an. Dreh weiter GEGEN den Uhrzeigersinn.\n'
                 'Ohne Strom ist beim schnellen Drehen ein Widerstand zu spüren, das ist normal.')
    halte, vorher = ergebnis['nach_pause'], 0
    for nr, soll in enumerate(NACH_PAUSE, 1):
        dialog.ausschalten(f' {nr}/{len(NACH_PAUSE)}  Netzteil AUSschalten.')
        _warte(motor, dialog, da=False)
        dialog.drehen(f'      Der Motor ist aus. {zeigertext(soll, vorher)}. Dann Netzteil EINschalten.', soll, ein=True)
        _warte(motor, dialog, da=True)
        time.sleep(ANLAUF)

        def ab(winkel):
            return rest(sinn * (winkel - ergebnis['mit_strom'][-1]['winkel']) - soll)
        halte.append(_messen(motor, dialog, f'E{nr}', soll, indizes, ab))
        vorher = soll
        sichern(ergebnis)

    ergebnis['zeilen'] = ergebnis['zeilen'] + auswerten(modell, grund, ergebnis['mit_strom'], halte)
    return _fertig(motor, ergebnis, sichern)


def _fertig(motor, ergebnis, sichern):
    ergebnis['gesendet'] = {p.TYPE_NAMES[t]: n for t, n in motor.sperre.sent.items()}
    ergebnis['unverlangt'] = {p.TYPE_NAMES.get(t, str(t)): daten for t, daten in motor.unverlangt.items()}
    if motor.unverlangt:
        ergebnis['zeilen'].append(('Hat der Motor von selbst etwas gemeldet?', str(ergebnis['unverlangt']), 'offen'))
    sichern(ergebnis)
    return ergebnis
