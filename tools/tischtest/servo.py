"""Der Servo des Greifers am Tisch, nur gelesen (Stufe G1). Ohne ROS und ohne dynamixel_sdk.

Das Programm schickt zwei Befehle: „Bist du da?“ (Ping) und „Lies ab Adresse …“ (Read). Jeder Befehl läuft durch
befehl(), das alles andere ablehnt.
"""
import time

from roboterarm_robstride.anschluss import Anschluss, AnschlussFehler
from roboterarm_greifer import xl330 as x

BAUDRATEN = (57600, 1000000, 115200, 2000000, 3000000, 4000000, 9600)       # ab Werk 57600
MODELLE = {1190: 'XL330-M077', 1200: 'XL330-M288'}
FEHLER = {0x01: 'Spannung', 0x04: 'zu warm', 0x10: 'elektrischer Fehler', 0x20: 'überlastet'}

VORHER = '''Vor dem Einschalten:
  - Der Servo bekommt 5 V, NIE die 26 V der RobStride-Motoren. Über 6 V geht er kaputt.
    Stell zuerst 5,0 V und 0,5 A ein und miss nach.
  - Waveshare-Adapter: Beide Jumper stehen auf B. Die 5 V liegen an seiner Schraubklemme.
    Er reicht sie direkt an den Servo weiter.
  - Miss am freien Ende des Servokabels nach, bevor der Servo dranhängt. Am Adapter steht D, V, G für
    Daten, Plus und Minus. Am Servo ist Pin 1 Minus, Pin 2 Plus und Pin 3 Daten.
  - Der Servo darf im Greifer sitzen oder lose sein. Er bewegt sich nicht.'''

NACHHER = 'Schalte jetzt das Netzteil aus und steck den Servo ab, BEVOR du es für die Motoren auf 26 V stellst.'

STUMM = '''Kein Servo antwortet. Prüf der Reihe nach:
  - Liegen 5 V am Servo an? Beim Einschalten blinkt er einmal rot.
  - Stehen am Waveshare-Adapter beide Jumper auf B?
  - Sitzt das Servokabel richtig herum: G an Pin 1, V an Pin 2, D an Pin 3?
  - Ist ein anderes Programm offen, zum Beispiel der Dynamixel Wizard?'''


class NurLesen(Exception):
    pass


def befehl(dxl_id, art, parameter=b''):
    """Ein Befehlspaket, aber nur zum Fragen und Lesen."""
    if art not in (x.INST_PING, x.INST_READ):
        raise NurLesen(f'Befehl 0x{art:02X} ist keine Leseanfrage')
    return x.instruction_packet(dxl_id, art, parameter)


def _antworten(anschluss, frist):
    leser, ende = x.PacketReader(), time.monotonic() + frist
    while (bleibt := ende - time.monotonic()) > 0:
        for dxl_id, art, parameter in leser.feed(anschluss.lesen(bleibt)):
            if dxl_id != 'crc' and art == x.INST_STATUS:        # gestörte Pakete zählen nicht
                yield dxl_id, parameter[1:]


def suchen(geraet, baudraten=BAUDRATEN):
    """Fragt bei jeder Baudrate, wer da ist: (Anschluss, Baudrate, [Nummern]) oder None."""
    for baud in baudraten:
        anschluss = Anschluss(geraet, baud)
        anschluss.senden(befehl(x.BROADCAST_ID, x.INST_PING))
        da = sorted({dxl_id for dxl_id, _ in _antworten(anschluss, 0.5)})
        if da:
            return anschluss, baud, da
        anschluss.schliessen()
    return None


def lesen(anschluss, dxl_id, register, versuche=3):
    adresse, laenge = register
    for _ in range(versuche):
        anschluss.senden(befehl(dxl_id, x.INST_READ, adresse.to_bytes(2, 'little') + laenge.to_bytes(2, 'little')))
        for von, daten in _antworten(anschluss, 0.1):
            if von == dxl_id and len(daten) == laenge:
                return x.from_bytes(daten, register in x.SIGNED)
    raise AnschlussFehler(f'Der Servo antwortet nicht auf die Frage nach Adresse {adresse}.')


def auswerten(baud, dxl_id, w):
    """[(Name, Text, 'gut', 'schlecht' oder 'offen')]"""
    volt, fehler = w['spannung'] / 10.0, w['fehler']
    return [
        ('Modell', MODELLE.get(w['modell'], f'unbekannt ({w["modell"]})'),
         'gut' if w['modell'] == x.MODEL_NUMBER else 'schlecht'),
        ('Nummer und Baudrate', f'{dxl_id} bei {baud}', 'gut' if (dxl_id, baud) == (1, 57600) else 'offen'),
        ('Firmware', f'{w["firmware"]}', 'gut'),
        ('Spannung', f'{volt:.1f} V'.replace('.', ','),
         'gut' if 4.8 <= volt <= 5.2 else 'offen' if 3.7 <= volt <= 6.0 else 'schlecht'),
        ('Temperatur', f'{w["temperatur"]} °C', 'gut' if w['temperatur'] < 50 else 'schlecht'),
        ('Fehler', ', '.join(t for bit, t in FEHLER.items() if fehler & bit) or 'keine', 'schlecht' if fehler else 'gut'),
        ('Moment', 'an' if w['moment'] else 'aus', 'schlecht' if w['moment'] else 'gut'),
        ('Stellung', f'{w["stellung"]} von {x.TICKS} je Umdrehung', 'gut'),
    ]


WERTE = {'modell': x.MODEL, 'firmware': x.FIRMWARE, 'betriebsart': x.OPERATING_MODE, 'stromgrenze': x.CURRENT_LIMIT,
         'moment': x.TORQUE_ENABLE, 'fehler': x.HARDWARE_ERROR, 'watchdog': x.BUS_WATCHDOG, 'strom': x.PRESENT_CURRENT,
         'stellung': x.PRESENT_POSITION, 'spannung': x.PRESENT_VOLTAGE, 'temperatur': x.PRESENT_TEMPERATURE}


def ablauf(geraet, dialog, sichern, kurz=False):
    """kurz: ohne Rückfragen."""
    if not kurz:
        dialog.sagen(VORHER)
        dialog.weiter('\nNetzteil einschalten.')
    while not (fund := suchen(geraet)):
        if kurz:
            raise AnschlussFehler(STUMM)
        dialog.sagen(STUMM)
        dialog.weiter('Dann noch einmal suchen.')
    anschluss, baud, da = fund
    try:
        if len(da) > 1:
            raise AnschlussFehler(f'Es antworten mehrere Servos: {da}. Steck nur einen an und starte neu.')
        werte = {name: lesen(anschluss, da[0], register) for name, register in WERTE.items()}
    finally:
        anschluss.schliessen()
    ergebnis = {'modell': 'XL330', 'nummer': da[0], 'baud': baud, 'werte': werte, 'zeilen': auswerten(baud, da[0], werte)}
    sichern(ergebnis)
    return ergebnis
