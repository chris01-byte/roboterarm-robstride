"""Wie ging ein Griff aus? Das Thema arm/griff, für das Roboterprogramm und für die App (contracts/griff.md).

Wer den Arm greifen lässt, meldet hier jedes Ergebnis, auch wenn der Gegenstand liegen blieb: Der Text sagt der Person in
einem Satz, warum. meldung() und satz() brauchen kein ROS.
"""
import json
import time
import uuid

from .flaeche import RAHMEN

GEGRIFFEN, ZU_SCHWER, NICHT_GEFUNDEN, NICHT_ERREICHBAR = 'gegriffen', 'zu_schwer', 'nicht_gefunden', 'nicht_erreichbar'
ZUGESTELLT, ZU_KURZ, LEER, VERLOREN, ABGEBROCHEN = 'zugestellt', 'zu_kurz_angefahren', 'leer', 'verloren', 'abgebrochen'
ERGEBNISSE = (GEGRIFFEN, ZU_SCHWER, NICHT_GEFUNDEN, NICHT_ERREICHBAR, ZUGESTELLT, ZU_KURZ, LEER, VERLOREN, ABGEBROCHEN)
THEMA = 'arm/griff'


def kilo(kg, stellen=1):
    return f'{kg:.{stellen}f}'.replace('.', ',') + ' kg'


def satz(ergebnis, gegenstand=None, gewicht=None):
    """Was die Person liest."""
    name = f'„{gegenstand}“' if gegenstand else 'Der Gegenstand'
    if ergebnis == ZU_SCHWER:
        wieviel = f'{"mindestens" if gewicht.mindestens else "etwa"} {kilo(gewicht.kg)}'
        if gewicht.mindestens and not gewicht.rutscht:
            wieviel += ', oder etwas hält den Gegenstand fest'
        return (f'{name} ist zu schwer: {wieviel}. Der Arm darf höchstens {kilo(gewicht.erlaubt_kg, 2)} heben. '
                'Der Gegenstand steht wieder an seinem Platz.')
    return {
        GEGRIFFEN: f'{name} ist im Greifer.',
        NICHT_GEFUNDEN: f'{name} wurde nicht gefunden. An der gemeldeten Stelle steht nichts.',
        NICHT_ERREICHBAR: f'{name} ist für den Arm nicht erreichbar.',
        ZUGESTELLT: f'{name} ist für den Arm zugestellt: Er sieht keinen Weg, auf dem er sicher nichts anderes berührt. '
                    'Bitte Platz machen oder den Gegenstand weiter nach vorn stellen.',
        ZU_KURZ: f'{name} ist von hier nicht sicher zu greifen: Der Roboter hat neben sich nicht weit genug nach hinten gesehen. '
                 'Er muss noch einmal von weiter weg heranfahren.',
        LEER: f'{name} war beim Zugreifen nicht mehr da.',
        VERLOREN: f'{name} ist aus dem Greifer gerutscht. Bitte nachsehen.',
        ABGEBROCHEN: 'Der Griff wurde abgebrochen. Bitte nachsehen, wo der Gegenstand steht.',
    }[ergebnis]


def meldung(ergebnis, gegenstand=None, gewicht=None, zeit=None, ort=None):
    """Der Inhalt von arm/griff als dict. gewicht: gewicht.Gewicht, falls gewogen wurde; zu_schwer braucht es.

    ort: wo der Gegenstand steht, den der Arm nicht greifen konnte, im Rahmen des Roboters (umsehen.Fund.ort).
    """
    if ergebnis == ZU_SCHWER and gewicht is None:
        raise ValueError('zu_schwer braucht das Gewicht')
    return {'schema_version': 1, 'id': uuid.uuid4().hex, 'ergebnis': ergebnis, 'gegenstand': gegenstand,
            'text': satz(ergebnis, gegenstand, gewicht),
            'gewicht_kg': None if gewicht is None else round(gewicht.kg, 2),
            'gewicht_mindestens': bool(gewicht and gewicht.mindestens),
            'erlaubt_kg': None if gewicht is None else gewicht.erlaubt_kg,
            'ort': None if ort is None else {'rahmen': RAHMEN} | {k: round(float(v), 3) for k, v in zip('xyz', ort, strict=True)},
            'zeit': time.time() if zeit is None else zeit}


class Griffmeldung:
    """Schreibt das letzte Ergebnis auf arm/griff und wiederholt es jede Sekunde, damit auch die App es bekommt, wenn sie erst
    später dazukommt."""

    def __init__(self, node, wiederholen_s=1.0):
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from std_msgs.msg import String
        self._string, self._letzte = String, None
        self._thema = node.create_publisher(String, THEMA, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_timer(wiederholen_s, self._senden)

    def _senden(self):
        if self._letzte is not None:
            self._thema.publish(self._letzte)

    def melden(self, ergebnis, gegenstand=None, gewicht=None, ort=None):
        inhalt = meldung(ergebnis, gegenstand, gewicht, ort=ort)
        self._letzte = self._string(data=json.dumps(inhalt, ensure_ascii=False))
        self._senden()
        return inhalt
