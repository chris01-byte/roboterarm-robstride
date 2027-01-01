"""Wie ein Auftrag an den Arm ausging, und was der Roboter danach tun soll (contracts/auftrag.md). Ohne ROS."""
from dataclasses import dataclass

from roboterarm_planning import griffmeldung

HOLEN, ABSTELLEN, HALTUNG = 'holen', 'abstellen', 'haltung'
WEITER, NOCHMAL, ANDERS_STEHEN, PERSON = range(4)       # wie in roboterarm_interfaces/msg/Ergebnis
STEHEN, ZURUECK, UEBERALL = range(3)

ABGESTELLT, KEIN_PLATZ, EINGENOMMEN, ZU_NAH = 'abgestellt', 'kein_platz', 'eingenommen', 'zu_nah'
KEIN_WEG, KEINE_FLAECHE, NICHT_FREIGEGEBEN = 'kein_weg', 'keine_flaeche', 'nicht_freigegeben'
STOERUNG, BESETZT, UNGUELTIG, HAND_VOLL, HAND_LEER = 'stoerung', 'besetzt', 'ungueltig', 'hand_voll', 'hand_leer'
AKKU_LEER = 'akku_leer'
GELUNGEN = griffmeldung.GEGRIFFEN, ABGESTELLT, EINGENOMMEN

# Was der Roboter danach tun soll. Ohne einen gemessenen Ort hilft es nicht, sich anders hinzustellen (nicht_erreichbar).
FOLGT = {
    griffmeldung.GEGRIFFEN: WEITER, ABGESTELLT: WEITER, EINGENOMMEN: WEITER,
    griffmeldung.LEER: NOCHMAL, KEINE_FLAECHE: NOCHMAL, BESETZT: NOCHMAL, griffmeldung.ABGEBROCHEN: NOCHMAL,
    griffmeldung.ZUGESTELLT: ANDERS_STEHEN, griffmeldung.ZU_KURZ: ANDERS_STEHEN, griffmeldung.NICHT_ERREICHBAR: ANDERS_STEHEN,
    KEIN_PLATZ: ANDERS_STEHEN,
    ZU_NAH: ANDERS_STEHEN, KEIN_WEG: ANDERS_STEHEN,
    griffmeldung.ZU_SCHWER: PERSON, griffmeldung.NICHT_GEFUNDEN: PERSON, griffmeldung.VERLOREN: PERSON,
    NICHT_FREIGEGEBEN: PERSON, STOERUNG: PERSON, UNGUELTIG: PERSON, HAND_VOLL: PERSON, HAND_LEER: PERSON, AKKU_LEER: PERSON,
}


@dataclass(frozen=True)
class Ausgang:
    """grund: ein Wort aus FOLGT. fahren: So darf der Roboter jetzt fahren. ort: (x, y, z) im Rahmen base_footprint oder None."""
    grund: str
    fahren: int
    in_der_hand: bool = False
    text: str = ''
    gewicht_kg: float = 0.0
    ort: tuple = None

    def __post_init__(self):
        if self.grund not in FOLGT:
            raise ValueError(f'unbekannter Grund {self.grund!r}')

    @property
    def gelungen(self):
        return self.grund in GELUNGEN

    @property
    def weiter(self):
        if self.grund == griffmeldung.NICHT_ERREICHBAR and self.ort is None:
            return PERSON
        return FOLGT[self.grund]


def satz(grund, gegenstand='', gewicht=None, in_der_hand=False):
    """Was die Person liest."""
    if grund == griffmeldung.ABGEBROCHEN:
        wo = f'{f"„{gegenstand}“" if gegenstand else "Der Gegenstand"} ist noch im Greifer.' if in_der_hand else 'Der Greifer ist leer.'
        return f'Der Auftrag wurde abgebrochen. {wo}'
    if grund in griffmeldung.ERGEBNISSE and (grund != griffmeldung.ZU_SCHWER or gewicht is not None):
        return griffmeldung.satz(grund, gegenstand or None, gewicht)
    name = f'„{gegenstand}“' if gegenstand else 'Der Gegenstand'
    return {
        griffmeldung.ZU_SCHWER: f'{name} ist zu schwer für den Arm. Er steht wieder an seinem Platz.',
        ABGESTELLT: f'{name} ist abgestellt.',
        KEIN_PLATZ: f'{name} ist noch im Greifer: Auf der Fläche ist vor dem Arm kein freier Platz. Bitte Platz machen.',
        EINGENOMMEN: 'Der Arm ist bereit zum Fahren.',
        ZU_NAH: 'Der Arm hat vor der Fläche nicht genug Platz. Der Roboter fährt erst ein Stück zurück.',
        KEIN_WEG: 'Der Arm findet von hier keinen freien Weg.',
        KEINE_FLAECHE: 'Der Roboter misst die Fläche vor sich gerade nicht.',
        NICHT_FREIGEGEBEN: 'Der Arm ist nicht freigegeben. Bitte den Arm in der App freigeben.',
        STOERUNG: 'Der Arm hat eine Störung und hält still. Bitte nachsehen.',
        BESETZT: 'Der Arm arbeitet gerade an einem anderen Auftrag.',
        UNGUELTIG: 'Mit diesem Auftrag kann der Arm nichts anfangen.',
        HAND_VOLL: 'Der Greifer hält schon etwas.',
        HAND_LEER: 'Der Greifer hält nichts, was er abstellen könnte.',
        AKKU_LEER: f'{name} bleibt stehen: Der Akku wird leer. Bitte erst laden.',
    }[grund]
