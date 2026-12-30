"""Die angeschlossene Gemini 305, über das Programmpaket des Herstellers (pyorbbecsdk2, Apache 2.0).

Die Kamera hat zwei Augen und kein eigenes Licht (Datenblatt V1.0): Sie braucht einen hellen Raum und Flächen mit Muster. Ab 5 cm
misst sie nur mit einer Voreinstellung für die Nähe (Abschnitt 4.8), sonst ab 9 cm. Dieses Programm wechselt zwischen den
Voreinstellungen, die sie mitbringt, und stellt am Ende die alte wieder her. Sonst ändert es nichts, auch nicht die Firmware.
"""
import time

import numpy as np

from auswerten import Linse

FEIN, GROB = (1280, 800), (848, 530)    # Bildpunkte. Der Hersteller nimmt GROB als Voreinstellung
EINSCHWINGEN = 20                       # so viele Bilder am Anfang zählen nicht, die Belichtung stellt sich noch ein
FRIST_S = 8.0                           # so lange darf kein Bild kommen
WECHSEL_S = 6.0                         # so lange darf eine neue Voreinstellung brauchen


class KeineKamera(RuntimeError):
    """Der Text sagt einer Person, was fehlt."""


def _zahlen(ding, *namen):
    return {n: float(getattr(ding, n)) for n in namen}


class Gemini:
    def __init__(self):
        try:
            import pyorbbecsdk
        except ImportError as e:
            raise KeineKamera(f'Das Programmpaket der Kamera fehlt ({e}). Bitte mit start.sh starten.') from e
        self.ob = pyorbbecsdk
        self.ob.Context.set_logger_level(self.ob.OBLogLevel.ERROR)
        self.kontext = self.ob.Context()
        geraete = self.kontext.query_devices()
        if geraete.get_count() == 0:
            raise KeineKamera('Ich finde keine Kamera. Steckt das USB-Kabel an beiden Seiten? Ist ein anderes Programm mit der Kamera offen?')
        try:
            self.geraet = geraete.get_device_by_index(0)
        except self.ob.OBError as e:
            raise KeineKamera(f'Die Kamera ist da, aber dieses Programm darf sie nicht öffnen ({e}). Bitte mit start.sh starten, '
                              'das fragt nach deinem Passwort.') from e
        self.vorher = self.geraet.get_current_preset_name()

    def schliessen(self):
        """Stellt die Voreinstellung wieder her, die sie am Anfang hatte."""
        self.waehlen(self.vorher)

    def voreinstellungen(self):
        liste = self.geraet.get_available_preset_list()
        return [liste.get_name_by_index(k) for k in range(len(liste))]

    def fuer_die_naehe(self):
        """Name der Voreinstellung, mit der sie am nächsten misst, oder ''."""
        namen = [n for n in self.voreinstellungen() if 'close' in n.lower() and 'dual' not in n.lower()]
        return min(namen, key=lambda n: 'accuracy' not in n.lower(), default='')

    def waehlen(self, name):
        """Nimmt eine der Voreinstellungen."""
        try:
            if self.geraet.get_current_preset_name() == name:
                return
            self.geraet.load_preset(name)
            ende = time.monotonic() + WECHSEL_S
            while self.geraet.get_current_preset_name() != name:
                if time.monotonic() > ende:
                    raise KeineKamera(f'Die Kamera nimmt die Einstellung „{name}“ nicht an.')
                time.sleep(0.2)
        except self.ob.OBError as e:
            raise KeineKamera(f'Die Kamera nimmt die Einstellung „{name}“ nicht an ({e}).') from e

    def angaben(self):
        """Wer sie ist, ohne Seriennummer."""
        i = self.geraet.get_device_info()
        aus = {'name': i.get_name(), 'firmware': i.get_firmware_version(), 'anschluss': i.get_connection_type(),
               'usb_nummer': f'{i.get_vid():04x}:{i.get_pid():04x}'}
        for name, frage in (('voreinstellung', self.geraet.get_current_preset_name), ('voreinstellungen', self.voreinstellungen),
                            ('arbeitsweise', lambda: self.geraet.get_depth_work_mode().name),
                            ('augenabstand_mm', lambda: float(self.geraet.get_baseline().baseline)),
                            ('groessen', self._groessen)):
            try:
                aus[name] = frage()
            except Exception as e:                              # nicht jede Firmware kennt jede Frage
                aus[name] = f'unbekannt ({type(e).__name__})'
        return aus

    def _groessen(self):
        """Welche Tiefenbilder bietet sie an diesem Anschluss an?"""
        liste = self.ob.Pipeline(self.geraet).get_stream_profile_list(self.ob.OBSensorType.DEPTH_SENSOR)
        alle = (liste.get_stream_profile_by_index(k).as_video_stream_profile() for k in range(liste.get_count()))
        return sorted({f'{p.get_width()}x{p.get_height()} {p.get_fps()}/s {str(p.get_format()).split(".")[-1]}' for p in alle})

    def suchbereich(self):
        """Wie viele Bildpunkte weit sie nach demselben Punkt im zweiten Auge sucht: 128, 256 (nur für die Nähe) oder None."""
        nummer = self.ob.OBPropertyID.OB_PROP_CURRENT_DISP_SEARCH_RANGE_MODE_INT
        try:
            return {1: 128, 2: 256}.get(self.geraet.get_int_property(nummer))
        except self.ob.OBError:
            return None                                         # nicht jede Firmware kennt die Frage

    def _profil(self, leitung, sensor, groesse, formate):
        """Das Bildformat dieser Größe mit höchstens 30 Bildern je Sekunde, oder None."""
        liste, beste = leitung.get_stream_profile_list(sensor), None
        for k in range(liste.get_count()):
            p = liste.get_stream_profile_by_index(k).as_video_stream_profile()
            passt = (p.get_width(), p.get_height()) == groesse and p.get_fps() <= 30 and (not formate or p.get_format() in formate)
            if passt and (beste is None or p.get_fps() > beste.get_fps()):
                beste = p
        return beste

    def werkswerte(self):
        """Linsen und Lage der Augen zueinander, wie der Hersteller sie gemessen hat, für die Kalibrierung des Arms (B2)."""
        ob, aus = self.ob, {}
        for name, sensor in (('tiefe', ob.OBSensorType.DEPTH_SENSOR), ('farbe', ob.OBSensorType.COLOR_SENSOR)):
            leitung = ob.Pipeline(self.geraet)
            for groesse in (FEIN, GROB):
                p = self._profil(leitung, sensor, groesse, ())
                if p is None:
                    continue
                werte = _zahlen(p.get_intrinsic(), 'width', 'height', 'fx', 'fy', 'cx', 'cy')
                werte['verzeichnung'] = _zahlen(p.get_distortion(), 'k1', 'k2', 'k3', 'k4', 'k5', 'k6', 'p1', 'p2')
                aus[f'{name}_{groesse[0]}x{groesse[1]}'] = werte
        return aus

    def strom(self, groesse):
        """Bild für Bild, bis niemand mehr fragt: (Linse, Tiefenbild (h, w) in m, wann es kam und wie spät, s)."""
        ob, leitung = self.ob, self.ob.Pipeline(self.geraet)
        p = self._profil(leitung, ob.OBSensorType.DEPTH_SENSOR, groesse, (ob.OBFormat.Y16,))
        if p is None:
            raise KeineKamera(f'Die Kamera bietet kein Tiefenbild mit {groesse[0]} x {groesse[1]} Punkten an.')
        i, einstellung = p.get_intrinsic(), ob.Config()
        linse = Linse(p.get_width(), p.get_height(), float(i.fx), float(i.fy), float(i.cx), float(i.cy))
        einstellung.enable_stream(p)
        leitung.start(einstellung)
        try:
            n, zuletzt = 0, time.monotonic()
            while True:
                satz = leitung.wait_for_frames(1000)
                bild = satz.get_depth_frame() if satz is not None else None
                if bild is None:
                    if time.monotonic() - zuletzt > FRIST_S:
                        raise KeineKamera('Von der Kamera kommen keine Bilder. Bitte das Kabel neu stecken, am besten direkt am '
                                          'Rechner, und noch einmal starten.')
                    continue
                n, zuletzt = n + 1, time.monotonic()
                if n <= EINSCHWINGEN:
                    continue
                roh = np.frombuffer(bild.get_data(), np.uint16).reshape(linse.hoehe, linse.breite)
                yield (linse, (roh * (bild.get_depth_scale() / 1000.0)).astype(np.float32),
                       (zuletzt, time.time() - bild.get_global_timestamp_us() / 1e6))
        finally:
            leitung.stop()

    def bilder(self, groesse, anzahl):
        """(Linse, Tiefenbilder (anzahl, h, w) in m, wie gleichmäßig sie kamen)."""
        alle, strom = [], self.strom(groesse)
        try:
            for bild in strom:
                alle.append(bild)
                if len(alle) == anzahl:
                    break
            suchbereich = self.suchbereich()                    # nur solange Bilder kommen, stimmt die Antwort sicher
        finally:
            strom.close()
        zeiten, spaet = np.array([b[2] for b in alle]).T
        takt = np.diff(zeiten)
        return alle[0][0], np.array([b[1] for b in alle]), {
            'je_s': round(1.0 / float(np.mean(takt)), 1), 'laengste_pause_ms': round(1000 * float(np.max(takt))),
            'verzug_ms': round(1000 * float(np.median(spaet)), 1), 'suchbereich': suchbereich}
