"""Prüft den Kameratest ohne Kamera: eine nachgebildete Gemini über einem künstlichen Tisch, auf den eine nachgebildete Person etwas stellt."""
import contextlib
import importlib.util
import json
import math
import struct
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

ORDNER = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ORDNER)]
import auswerten  # noqa: E402
import kamera as echte  # noqa: E402
import licht  # noqa: E402
import livebild  # noqa: E402
from roboterarm_nachmessen import tiefe  # noqa: E402

spec = importlib.util.spec_from_file_location('kameratest_main', ORDNER / '__main__.py')
haupt = importlib.util.module_from_spec(spec)
spec.loader.exec_module(haupt)

FEIN, GROB = (640, 400), (424, 266)     # kleiner als an der Kamera, dann geht das Zeichnen schneller
TISCH = tiefe.Box('tisch', (0.0, 0.0, -0.02), (1.4, 1.4, 0.04))


NAH, STRENG = 'Close Range Default', 'Close Range High Accuracy'


@pytest.fixture(autouse=True)
def schneller(monkeypatch):
    monkeypatch.setattr(haupt, 'FEIN', FEIN)
    monkeypatch.setattr(haupt, 'GROB', GROB)
    monkeypatch.setattr(haupt, 'BILDER', 8)
    monkeypatch.setattr(livebild, 'im_browser', lambda adresse: None)
    monkeypatch.setattr(livebild, 'PORT', 0)


def blick(abstand=0.46, neigung=50.0, seite=180.0, rollen=0.0):
    """Lage einer Kamera, die von dort auf den Ursprung sieht."""
    e, a = math.radians(neigung), math.radians(seite)
    zurueck = np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])
    z = -zurueck
    x = np.cross(z, [0.0, 0.0, 1.0])
    x /= np.linalg.norm(x)
    y, m = np.cross(z, x), np.eye(4)
    c, s = math.cos(math.radians(rollen)), math.sin(math.radians(rollen))
    m[:3, :3] = np.column_stack([c * x + s * y, c * y - s * x, z])
    m[:3, 3] = abstand * zurueck
    return m


class Attrappe:
    """Wie kamera.Gemini, nur künstlich. dinge: was gerade auf dem Tisch steht. glatt: Namen der Körper ohne Muster."""

    def __init__(self, lage=None, rauschen=0.0010, dinge=(), massstab=0.0, je_s=30.0, nah=NAH, glatt=()):
        self.lage, self.rauschen, self.dinge = blick() if lage is None else lage, rauschen, list(dinge)
        self.massstab, self.je_s, self.zufall, self.nah, self.glatt = massstab, je_s, np.random.default_rng(0), nah, set(glatt)
        self.gewaehlt, self.gemalt, self.hell, self.belichtet = ['Default'], {}, 1.0, 30000

    def angaben(self):
        return {'name': 'Attrappe', 'firmware': '1.0', 'anschluss': 'USB3.2', 'voreinstellung': 'Default',
                'voreinstellungen': ['Default', NAH, STRENG]}

    def werkswerte(self):
        return {'tiefe_1280x800': {'fx': 663.0}}

    def fuer_die_naehe(self):
        return self.nah

    def waehlen(self, name):
        self.gewaehlt.append(name)

    def schliessen(self):
        self.waehlen('Default')

    def _bild(self, groesse):
        b, h = groesse
        f, koerper = 663.0 * b / 1280, [TISCH, *self.dinge]
        cam = tiefe.DepthCamera(b, h, f, f, b / 2, h / 2, 0.04, 1.5, self.rauschen, self.massstab, 0.6, 6.0 if self.rauschen else 0.0, 2.5)
        bild = tiefe.render(cam, self.lage, koerper, rng=self.zufall)
        if self.glatt:                                          # ohne Muster findet sie kaum etwas, und davon ist vieles falsch
            weit = np.array([tiefe.hits(self.lage[:3, 3], cam.rays() @ self.lage[:3, :3].T, k) for k in koerper])
            wo = np.isin(weit.argmin(axis=0), [i for i, k in enumerate(koerper) if k.name in self.glatt]) & (weit.min(axis=0) < 5.0)
            wirr = bild * self.zufall.uniform(0.8, 1.2, bild.shape)
            bild = np.where(wo, np.where(self.zufall.random(bild.shape) < 0.2, wirr, 0.0), bild)
        return auswerten.Linse(b, h, f, f, b / 2, h / 2), bild.astype(np.float32)

    @contextlib.contextmanager
    def belichtung(self, laengstens):
        self.belichtet = laengstens or 30000
        yield
        self.belichtet = 30000

    def bilder(self, groesse, anzahl, je_s=30):
        szene = tuple(self.dinge), frozenset(self.glatt), self.lage.tobytes()
        if self.gemalt.get(groesse, (None,))[0] != szene:       # vier Bilder zeichnen genügt, sie wiederholen sich
            self.gemalt[groesse] = szene, [self._bild(groesse) for _ in range(4)]
        vier = self.gemalt[groesse][1]
        if self.hell < 1.0:                                     # je dunkler, desto mehr Bildpunkte bleiben leer, zuerst bei der strengen Einstellung
            noetig = 0.5 if self.gewaehlt[-1] == STRENG else 0.1
            da = self.zufall.random(vier[0][1].shape) < self.hell * self.belichtet / 30000 / noetig
            vier = [(linse, np.where(da, b, 0.0).astype(np.float32)) for linse, b in vier]
        return vier[0][0], np.array([vier[k % 4][1] for k in range(anzahl)]), {'je_s': self.je_s, 'laengste_pause_ms': 40, 'verzug_ms': 45.0}

    def vorschau(self):
        while True:
            linse, bilder, _ = Attrappe.bilder(self, GROB, 1)
            time.sleep(0.01)
            yield linse, bilder[0], ('image/bmp', b'BM')

    def strom(self, groesse):
        """Ein Buch kommt näher. Ab 4,5 cm misst sie nur noch Unsinn."""
        b, h = groesse
        for k in range(1000):
            z = max(0.004, 0.12 - 0.001 * k)
            wirr = self.zufall.uniform(0.02, 0.5, (h, b))
            yield None, (np.full((h, b), z) if z > 0.045 else wirr).astype(np.float32), (0.1 * k, 0.045)


class Person:
    """Stellt hin, was das Programm nennt, und liest den Zollstock ab. dinge: Name -> (Zahlen, Körper)."""

    def __init__(self, kamera, dinge, antworten=()):
        self.kamera, self.dinge, self.antworten, self.gesagt, self.naechstes = kamera, dinge, list(antworten), [], ()

    def sagen(self, text=''):
        self.gesagt.append(text)

    def weiter(self, text):
        if any('Zeitung' in g for g in self.gesagt):
            self.kamera.glatt.discard('tisch')
        self.gesagt.append(text)
        if 'Stell es allein' in text:
            self.kamera.dinge = list(self.naechstes)

    def frage(self, text, antworten):
        self.gesagt.append(text)
        if self.antworten:
            return self.antworten.pop(0)
        return 'ja' if 'Schutzfolie' in text else 'nein'

    def zahlen(self, text, anzahl):
        name = next(n for n in ('Dose', 'Flasche', 'Becher', 'Schachtel') if n in text).lower()
        zahlen, self.naechstes = self.dinge.get(name, ((), ()))
        assert not zahlen or len(zahlen) == anzahl
        return list(zahlen)


DOSE = (66, 115), (tiefe.Cylinder('ziel', 0.01, -0.01, 0.0, 0.033, 0.115),)
FLASCHE = (68, 220), (tiefe.Bottle('ziel', -0.01, 0.02, 0.0, 0.034, 0.220, 0.130, 0.014),)
BECHER = (80, 95), (tiefe.Cup('ziel', 0.0, 0.01, 0.0, 0.040, 0.095, 0.004, 0.006),)
SCHACHTEL = (45, 90, 120), (tiefe.Box('ziel', (0.0, 0.0, 0.060), (0.045, 0.090, 0.120), 0.5),)
ALLES = {'dose': DOSE, 'flasche': FLASCHE, 'becher': BECHER, 'schachtel': SCHACHTEL}


@pytest.mark.parametrize('neigung, seite, rollen', [(50, 180, 0), (42, 130, 4), (63, 250, -7)])
def test_the_table_tells_how_the_camera_stands(neigung, seite, rollen):
    a = Attrappe(blick(0.45, neigung, seite, rollen))
    linse, bild = a._bild(GROB)
    t = auswerten.tisch_finden(linse.punkte(bild))
    assert (t.abstand, t.neigung) == (pytest.approx(0.45, abs=0.002), pytest.approx(neigung, abs=0.4))
    np.testing.assert_allclose(t.lage[:3, :3] @ t.lage[:3, :3].T, np.eye(3), atol=1e-9)
    assert np.linalg.det(t.lage[:3, :3]) == pytest.approx(1.0)
    auge = t.lage[:3, 3]
    assert auge[2] == pytest.approx(0.45 * math.sin(math.radians(neigung)), abs=0.002) and auge[0] < 0 and abs(auge[1]) < 0.002
    assert np.percentile(np.abs(t.punkte(linse.punkte(bild))[:, 2]), 95) < 0.013


def test_the_whole_test_with_a_good_camera():
    bilder, k = {}, Attrappe()
    t = haupt.Kameratest(Person(k, ALLES, ['dose']), k, bilder=lambda name, b: bilder.update({name: b}))
    assert t.lauf(), t.zeilen
    assert [z[0] for z in t.zeilen] == ['Dein Tisch', 'Bilder', 'Rauschen', 'Ebene', 'Dose', 'Flasche', 'Becher', 'Schachtel', 'Dose', 'Maßstab', 'Nahbereich']
    for d in t.bericht['dinge']:
        for modus in ('fein', 'grob', 'fern'):
            m = d[modus]
            assert m['ok'] and abs(m['breite_mm'] - min(d['zollstock_mm'][:-1])) < 10 and abs(m['hoehe_mm'] - d['zollstock_mm'][-1]) < 5, (d['ding'], modus, m)
            assert m['geister_zellen'] < 30 and (m['gesehen'] > 0.8 or d['ding'] == 'schachtel'), (d['ding'], modus, m)
    assert t.bericht['nahbereich_mm'] == pytest.approx(50, abs=2) and t.bericht['massstab'] == pytest.approx(1.0, abs=0.01)
    assert t.bericht['modi'] == {'fein': [NAH, '640x400'], 'grob': [NAH, '424x266'], 'fern': ['Default', '640x400']}
    assert set(bilder) == {f'{n}_{m}' for n in ('eigen', 'leer', 'dose1', 'dose2', 'flasche1', 'becher1', 'schachtel1')
                           for m in ('fein', 'fein_einzeln', 'grob', 'fern')}
    json.dumps(t.bericht)                                       # alles lässt sich speichern


@pytest.mark.parametrize('fehler, erwartet', [({'massstab': 0.05}, {'Maßstab'}), ({'rauschen': 0.0035}, {'Rauschen'}), ({'je_s': 10.0}, {'Bilder'})])
def test_a_wrong_scale_strong_noise_and_a_slow_cable_show_up(fehler, erwartet):
    k = Attrappe(**fehler)
    t = haupt.Kameratest(Person(k, {'dose': DOSE}), k)
    assert not t.lauf()
    schlecht = {z[0] for z in t.zeilen if z[2] == 'schlecht'}
    assert erwartet <= schlecht and 'Nahbereich' not in schlecht
    assert 'rauschen' in fehler or schlecht == erwartet
    assert 'massstab' not in fehler or t.bericht['massstab'] == pytest.approx(1.05, abs=0.01)


def test_a_plain_table_is_a_result_and_a_newspaper_helps():
    """Die Kamera hat kein eigenes Licht. Eine glatte weiße Platte sieht sie kaum, und genau das soll der Test zeigen."""
    bilder, k = {}, Attrappe(glatt={'tisch'})
    p = Person(k, {'dose': DOSE})
    t = haupt.Kameratest(p, k, bilder=lambda name, b: bilder.update({name: b}))
    assert not t.lauf()
    assert [z[0] for z in t.zeilen if z[2] == 'schlecht'] == ['Dein Tisch']
    assert t.bericht['eigener_tisch'].get('richtig', 0.0) < 0.3 and t.bericht['leerer_tisch']['fein']['richtig'] > 0.9
    assert sum('Zeitung' in g for g in p.gesagt) == 1 and {'eigen_fein', 'leer_fein'} <= set(bilder)


def test_a_camera_that_is_not_ready_says_nothing_about_the_table():
    """Die Schutzfolie ist noch drauf. Das darf nicht als „dein Tisch ist zu glatt“ im Bericht stehen."""
    k = Attrappe(glatt={'tisch'})
    p = Person(k, {}, ['nein'])
    sagen = p.sagen

    def hoeren(text=''):
        sagen(text)
        if 'ändere das bitte' in text:
            k.glatt.clear()
    p.sagen = hoeren
    t = haupt.Kameratest(p, k)
    t.vorstellen()
    t.leerer_tisch()
    assert t.zeilen[0][0] == 'Dein Tisch' and t.zeilen[0][2] == 'gut' and t.bericht['eigener_tisch']['richtig'] > 0.9
    assert not any('Zeitung' in g for g in p.gesagt)


def test_if_even_the_newspaper_does_not_help_it_stops():
    """Es fragte sonst endlos nach mehr Muster."""
    bilder, k = {}, Attrappe(glatt={'tisch'})
    p = Person(k, ALLES)
    p.weiter = p.gesagt.append                                  # die Zeitung ändert nichts
    t = haupt.Kameratest(p, k, bilder=lambda name, b: bilder.update({name: b}))
    with pytest.raises(echte.KeineKamera, match='Hier hört der Test auf'):
        t.lauf()
    assert p.gesagt.count('Bereit?') == 3 and 'eigen_fein' in bilder


def test_something_left_on_the_table_is_noticed():
    """Im ersten Test stand noch eine Tasse da. Das Programm verlangte daraufhin immer mehr Muster."""
    k = Attrappe(dinge=BECHER[1])
    p = Person(k, {})
    weiter = p.weiter
    p.weiter = lambda text: (weiter(text), k.dinge.clear() if any('steht noch etwas' in g for g in p.gesagt) else None)
    t = haupt.Kameratest(p, k)
    t.vorstellen()
    t.leerer_tisch()
    assert sum('steht noch etwas' in g for g in p.gesagt) == 1 and not any('Zeitung' in g for g in p.gesagt)
    assert t.bericht['eigener_tisch']['richtig'] > 0.9


def test_a_camera_that_was_moved_is_no_problem():
    """Im ersten Test stand sie am Ende 13 Grad steiler. Fünf Messungen gingen dadurch verloren."""
    k = Attrappe()
    p = Person(k, {'schachtel': SCHACHTEL})
    t = haupt.Kameratest(p, k)
    t.vorstellen()
    t.leerer_tisch()
    k.lage = blick(0.43, 62, 195)
    assert t.ding('schachtel', 'eine Schachtel') and t.zeilen[-1][2] == 'gut', t.zeilen[-1]
    assert sum('steht anders als vorhin' in g for g in p.gesagt) == 1


def test_a_plain_cup_is_a_result_too():
    k = Attrappe(glatt={'ziel'})
    p = Person(k, {'becher': BECHER})
    t = haupt.Kameratest(p, k)
    assert not t.lauf()
    assert [z[0] for z in t.zeilen if z[2] == 'schlecht'] == ['Becher'] and len(t.bericht['dinge']) == 1
    assert 'massstab' not in t.bericht and sum('Stell es allein' in g for g in p.gesagt) <= 2          # fragt nicht endlos nach


@pytest.mark.parametrize('nah', ['', 'klemmt'])
def test_without_a_setting_for_the_near_range_it_uses_the_one_it_has(nah, monkeypatch):
    k = Attrappe(nah=nah)
    if nah:
        waehlen = k.waehlen
        monkeypatch.setattr(k, 'waehlen', lambda name: waehlen(name) if name != 'klemmt' else (_ for _ in ()).throw(echte.KeineKamera('nimmt sie nicht')))
    t = haupt.Kameratest(Person(k, {}), k)
    t.vorstellen()
    assert t.modi == {'fein': ('Default', FEIN), 'grob': ('Default', GROB)} and ('naehe_geht_nicht' in t.bericht) == bool(nah)


@pytest.mark.parametrize('abstand, neigung, wort', [(0.60, 25, 'zu flach'), (0.36, 80, 'zu steil'), (0.24, 50, 'etwa 35 cm')])
def test_it_says_how_to_move_the_camera(abstand, neigung, wort):
    k = Attrappe(blick(abstand, neigung))
    p = Person(k, {})

    def weiter(text):
        if any(wort in g for g in p.gesagt):
            k.lage = blick()                                    # die Person hört darauf
    p.weiter = weiter
    t = haupt.Kameratest(p, k)
    t.vorstellen()
    t.leerer_tisch()
    assert any(wort in g for g in p.gesagt) and t.tisch['fein'].neigung == pytest.approx(50, abs=0.5)


def test_it_says_where_to_put_the_object():
    k = Attrappe()
    daneben = tiefe.Cylinder('ziel', 0.02, 0.16, 0.0, 0.033, 0.115)
    p = Person(k, {'dose': (DOSE[0], (daneben,))})
    t = haupt.Kameratest(p, k)
    t.vorstellen()
    t.leerer_tisch()
    weiter = p.weiter

    def hoeren(text):
        if any('nach rechts' in g for g in p.gesagt):
            p.naechstes = DOSE[1]
        weiter(text)
    p.weiter = hoeren
    assert t.ding('dose', 'eine Dose') and t.zeilen[-1][2] == 'gut'
    assert any('cm nach rechts' in g for g in p.gesagt)


def test_two_things_and_nothing_are_told_apart():
    k = Attrappe()
    t = haupt.Kameratest(Person(k, {}), k)
    t.vorstellen()
    t.leerer_tisch()
    k.dinge = [tiefe.Cylinder('a', 0.0, 0.05, 0.0, 0.033, 0.115), tiefe.Cylinder('b', 0.0, -0.05, 0.0, 0.033, 0.115)]
    aus = t.aufnehmen()
    assert 'zwei Dinge' in t._hilfe(aus['fein'], t._messen(aus['fein'], 'fein', 'dose'))
    k.dinge = []
    aus = t.aufnehmen()
    assert 'Ich sehe nichts' in t._hilfe(aus['fein'], t._messen(aus['fein'], 'fein', 'dose'))


def test_a_bottle_that_ends_outside_the_image_is_not_measured():
    """Ihr Verschluss fehlte im Bild. Gemessen kamen 2 cm zu wenig Höhe heraus, ohne ein Wort."""
    k = Attrappe(blick(0.35, 50))
    t = haupt.Kameratest(Person(k, {}), k)
    linse, leer, _ = k.bilder(FEIN, 4)
    t.tisch = {'fein': auswerten.leerer_tisch(leer, linse)[0]}
    k.dinge = FLASCHE[1]
    aufnahme = k.bilder(FEIN, 4)
    m = t._messen(aufnahme, 'fein', 'flasche')
    assert not m.ok and 'ragt aus dem Bild' in t._hilfe(aufnahme, m)


def test_points_in_the_air_beside_the_object_are_counted():
    """Wirkliche Kameras verschmieren Kanten. Das misst der Test, denn für den Arm sind solche Punkte Hindernisse."""
    linse, bilder, _ = Attrappe(dinge=DOSE[1]).bilder(FEIN, 4)
    tisch, bild = auswerten.tisch_finden(linse.punkte(Attrappe()._bild(FEIN)[1])), auswerten.mitteln(bilder)
    m = auswerten.gegenstand(bilder, linse, tisch, 'dose', haupt.Kameratest(None, None).cfg)
    assert auswerten.geister(bild, linse, tisch, m, 'dose', 0.002)[0] < 15
    mit = Attrappe(dinge=[*DOSE[1], tiefe.Box('geist', (0.0, 0.07, 0.05), (0.01, 0.01, 0.03))]).bilder(FEIN, 4)[1]
    assert auswerten.geister(auswerten.mitteln(mit), linse, tisch, m, 'dose', 0.002)[0] >= 30
    raender = auswerten.raender(bild, linse, tisch, m, 'dose')
    assert all(r[-1] > 0.85 for r in raender.values())


def test_fine_images_are_combined_before_measuring():
    """Mit viermal so vielen Punkten reichte das Rauschen weiter hinaus, und eine Schachtel kam 5 mm zu breit heraus."""
    laut = {'rauschen': 0.001, 'dinge': SCHACHTEL[1]}
    linse, leer = Attrappe(rauschen=0.0)._bild((1280, 800))
    klein, k = auswerten.halbieren(leer, linse)
    assert (k.breite, k.hoehe) == (640, 400) and klein.shape == (400, 640)
    tisch, cfg = auswerten.tisch_finden(linse.punkte(leer)), haupt.Kameratest(None, None).cfg
    assert np.abs(tisch.punkte(k.punkte(klein))[:, 2]).max() < 0.001                    # die Linse passt zum kleinen Bild
    bilder = Attrappe(**laut).bilder((1280, 800), 4)[1]
    m = auswerten.gegenstand(bilder, linse, tisch, 'schachtel', cfg)
    assert m.ok and 1000 * m.width == pytest.approx(45, abs=4) and 1000 * m.length == pytest.approx(90, abs=8)
    kante = np.full((4, 4), 0.300)
    kante[:, 1:] = 0.400
    assert auswerten.halbieren(kante, linse)[0].tolist() == [[0.0, 0.4], [0.0, 0.4]]    # nichts dazwischen


def test_input_in_centimetres_is_understood(monkeypatch):
    g = haupt.Gespraech()
    for eingabe, soll in (('66 115', [66, 115]), ('6,6 11,5', [66, 115]), ('', [])):
        monkeypatch.setattr('builtins.input', lambda _, e=eingabe: e)
        assert g.zahlen('?', 2) == pytest.approx(soll)
    antworten = iter(['66', 'abc', '66 115'])
    monkeypatch.setattr('builtins.input', lambda _: next(antworten))
    assert g.zahlen('?', 2) == [66, 115]


@pytest.fixture
def start(tmp_path, monkeypatch):
    """Startet das Programm so, wie die Person es tut: (Kamera, Person) -> (Rückgabewert, Bericht, Bilder)."""
    monkeypatch.setenv('HOME', str(tmp_path))
    monkeypatch.delenv('SUDO_USER', raising=False)

    def starten(kamera, person, argumente=()):
        monkeypatch.setattr(haupt, 'Gemini', kamera)
        monkeypatch.setattr(haupt, 'Gespraech', lambda: person)
        wert, berichte = haupt.main(argumente), sorted((tmp_path / 'kameratest').glob('*.json'))
        if not berichte:
            return wert, None, None
        return wert, json.loads(berichte[0].read_text(encoding='utf-8')), np.load(berichte[0].with_suffix('.npz'))
    return starten


def test_report_and_depth_images_are_saved(start):
    """Der Bericht und die Bilder reichen, um hinterher alles nachzurechnen. Danach hat die Kamera ihre alte Einstellung."""
    k = Attrappe()
    wert, bericht, bilder = start(lambda: k, Person(k, {'dose': DOSE}))
    assert wert == 0 and k.gewaehlt[-1] == 'Default'
    assert bericht['dinge'][0]['ding'] == 'dose' and bericht['ergebnis'][-1][2] == 'gut' and bericht['linsen']['fein']['breite'] == FEIN[0]
    linse = auswerten.Linse(**bericht['linsen']['fein'])
    leer, dose = bilder['leer_fein'] / 10000, bilder['dose1_fein'] / 10000
    assert (dose > 0).mean() < 0.6 < (bilder['eigen_fein'] > 0).mean()                 # nur der Umkreis, nicht die Wohnung dahinter
    m = auswerten.gegenstand(dose[None], linse, auswerten.tisch_finden(linse.punkte(leer)), 'dose', haupt.Kameratest(None, None).cfg)
    assert m.ok and 1000 * m.width == pytest.approx(66, abs=3)


def test_what_is_measured_survives_a_failure(start, monkeypatch):
    """Das Kabel rutscht mitten im Test heraus."""
    k = Attrappe()
    p = Person(k, ALLES)
    bilder, zahl = k.bilder, []

    def kaputt(groesse, anzahl):
        zahl.append(1)
        if len(zahl) > 7:
            raise type('OBError', (Exception,), {})('uvc -1')
        return bilder(groesse, anzahl)
    monkeypatch.setattr(k, 'bilder', kaputt)
    wert, bericht, gespeichert = start(lambda: k, p)
    assert wert == 1 and 'uvc -1' in bericht['fehler'] and [d['ding'] for d in bericht['dinge']] == ['dose'] and 'dose1_fein' in gespeichert.files
    assert any('Kabel' in g for g in p.gesagt) and any('.npz' in g for g in p.gesagt) and k.gewaehlt[-1] == 'Default'


def test_without_a_camera_nothing_is_saved(start):
    def fehlt():
        raise echte.KeineKamera('Ich finde keine Kamera.')
    p = Person(None, {})
    assert start(fehlt, p) == (1, None, None) and not any('.npz' in g for g in p.gesagt)


# ---- der Lichttest --------------------------------------------------------------------------------------------------------

HELL = {'so hell wie möglich': 1.0, 'abends': 0.05, 'so dunkel': 0.0005, 'Taschenlampe': 0.6}


def im_licht(k):
    """Eine Person, die nur das Licht ändert."""
    p = Person(k, {})
    p.weiter = lambda text: (p.gesagt.append(text), setattr(k, 'hell', next((h for wort, h in HELL.items() if wort in text), k.hell)))
    return p


def test_how_dark_it_may_get(start, monkeypatch):
    monkeypatch.setattr(licht, 'FEIN', FEIN)
    monkeypatch.setattr(licht, 'DUNKEL_S', 0.0)
    monkeypatch.setattr(licht, 'STUFEN', [(n, text, 0.0) for n, text, _ in licht.STUFEN])
    k = Attrappe(dinge=[*DOSE[1], tiefe.Cup('tasse', 0.0, 0.13, 0.0, 0.040, 0.095, 0.004, 0.006)])
    p = im_licht(k)
    wert, bericht, bilder = start(lambda: k, p, ['licht'])
    s = bericht['stufen']
    assert wert == 0 and list(s) == ['hell', 'abends', 'dunkel', 'Taschenlampe'] and set(s['hell']) == {'streng', 'normal', 'lang'}
    assert all(min(w) > 0.95 for w in s['hell'].values()) and all(max(w) < 0.05 for w in s['dunkel'].values())
    assert s['abends']['streng'][0] < 0.2 < s['abends']['normal'][0] < 0.7 < s['abends']['lang'][0] and s['Taschenlampe']['normal'][0] > 0.9
    assert min(bericht['punkte'].values()) > 1000 and set(bilder.files) == {f'{a}_{b}' for a in s for b in s['hell']}
    assert k.gewaehlt[-1] == 'Default' and k.belichtet == 30000
    assert any('dunkel' in g and 'zu wenig' in g for g in p.gesagt)


def test_the_light_test_needs_the_settings_for_the_near_range():
    k = Attrappe()
    monkey = k.angaben()
    k.angaben = lambda: {**monkey, 'voreinstellungen': ['Default']}
    with pytest.raises(echte.KeineKamera, match='keine Einstellung für die Nähe'):
        licht.Lichttest(Person(k, {}), k).lauf()


# ---- das Livebild ---------------------------------------------------------------------------------------------------------


def holen(adresse, **kopf):
    with urllib.request.urlopen(urllib.request.Request(adresse, headers=kopf), timeout=5.0) as antwort:
        return antwort.headers['Content-Type'], antwort.read()


def warten(bis):
    ende = time.time() + 10.0
    while not bis() and time.time() < ende:
        time.sleep(0.02)
    assert bis()


def test_the_live_picture_is_there_while_the_person_works_and_only_on_this_computer():
    k = Attrappe()
    live = livebild.Livebild(k.vorschau)
    live.urteil = lambda linse, tiefe_: (f'{linse.breite} breit', True)
    with live:
        assert live.server.server_address[0] == '127.0.0.1' and live.adresse.startswith('http://127.0.0.1:')
        warten(lambda: live.nummer > 2 and live.text)
        art, seite = holen(live.adresse)
        assert art.startswith('text/html') and 'Kreuz'.encode() in seite
        stand = json.loads(holen(live.adresse + 'stand')[1])
        assert stand['text'] == '424 breit' and stand['gut'] and stand['nummer'] > 2
        assert holen(live.adresse + 'bild?7') == ('image/bmp', b'BM')
        for pfad, kopf, fehler in (('bild', {'Host': 'boese.example'}, 403), ('gibtesnicht', {}, 404)):
            with pytest.raises(urllib.error.HTTPError) as e:
                holen(live.adresse + pfad, **kopf)
            assert e.value.code == fehler
    assert not live._faden.is_alive() and live.fehler is None
    adresse, nummer = live.adresse, live.nummer
    time.sleep(0.1)
    assert live.nummer == nummer and 'Terminal' in json.loads(holen(adresse + 'stand')[1])['text']         # die Kamera ist frei, die Seite noch da
    with live:
        assert live.adresse == adresse


def test_the_text_above_the_picture_helps_to_place_camera_and_object():
    k = Attrappe()
    t = haupt.Kameratest(Person(k, {}), k)
    t.vorstellen()
    assert t._stand(*k._bild(GROB)) == ('Passt: 35 cm über dem Tisch, Blick 50 Grad nach unten.', True)
    assert 'zu steil' in t._stand(*Attrappe(blick(0.36, 80))._bild(GROB))[0]
    assert 'keine Tischfläche' in t._stand(*Attrappe(glatt={'tisch'})._bild(GROB))[0]
    t.leerer_tisch()
    assert t._platz(*k._bild(GROB)) == ('Stell es dorthin, wo das Kreuz ist.', False)
    k.dinge = [tiefe.Cylinder('ziel', 0.02, 0.12, 0.0, 0.033, 0.115)]
    assert 'cm nach rechts' in t._platz(*k._bild(GROB))[0]
    k.dinge = DOSE[1]
    text, passt = t._platz(*k._bild(GROB))
    assert passt and 'Steht richtig' in text


def test_the_test_goes_on_without_a_live_picture():
    k = Attrappe()

    def kaputt():
        raise OSError('kein Farbbild')
        yield
    p = Person(k, {'dose': DOSE})
    live = livebild.Livebild(kaputt)
    weiter = p.weiter
    p.weiter = lambda text: (warten(lambda: live.fehler or not live.server), weiter(text))
    t = haupt.Kameratest(p, k, livebild=live)
    assert t.lauf() and any('Livebild ging nicht (kein Farbbild)' in g for g in p.gesagt) and any('http://127.0.0.1:' in g for g in p.gesagt)


# ---- das Programmpaket der Kamera, nachgebildet ---------------------------------------------------------------------------


class Profil:
    def __init__(self, groesse, fps, format_='Y16'):
        self.groesse, self.fps, self.format = groesse, fps, format_

    def as_video_stream_profile(self):
        return self

    def get_width(self):
        return self.groesse[0]

    def get_height(self):
        return self.groesse[1]

    def get_fps(self):
        return self.fps

    def get_format(self):
        return self.format

    def get_intrinsic(self):
        return SimpleNamespace(width=self.groesse[0], height=self.groesse[1], fx=660.0, fy=661.0, cx=639.0, cy=401.0)

    def get_distortion(self):
        return SimpleNamespace(**dict.fromkeys(('k1', 'k2', 'k3', 'k4', 'k5', 'k6', 'p1', 'p2'), 0.0))


class Liste(list):
    get_name_by_index = list.__getitem__


class Farbbild:
    """Links rot, rechts grau, als YUYV oder als fertiges JPEG."""

    def __init__(self, groesse, format_):
        self.groesse, self.format = groesse, format_

    def get_width(self):
        return self.groesse[0]

    def get_height(self):
        return self.groesse[1]

    def get_format(self):
        return self.format

    def get_data(self):
        if self.format == 'MJPG':
            return np.frombuffer(b'\xff\xd8JPEG', np.uint8)
        b, h = self.groesse
        bild = np.zeros((h, b, 2), np.uint8)
        bild[:, :b // 2] = [[76, 85], [76, 255]] * (b // 4)
        bild[:, b // 2:] = 128
        return bild.reshape(-1)


@pytest.fixture
def paket(monkeypatch):
    """pyorbbecsdk mit einer Kamera, die immer 300 mm misst. Zählt, wie oft der Strom läuft."""
    tiefen, zustand = [Profil((848, 530), 60), Profil((848, 530), 30), Profil((1280, 800), 30, 'RLE'), Profil((1280, 800), 15)], {'offen': 0, 'kameras': 1, 'jetzt': 'Default', 'nimmt': True, 'farbe': 'YUYV', 'zahlen': {9: 2, 7: 30458}}

    class Bild:
        def __init__(self, groesse):
            self.groesse = groesse

        def get_depth_frame(self):
            return self

        def get_color_frame(self):
            return Farbbild(self.groesse, zustand['farbe']) if zustand['farbe'] else None

        def get_width(self):
            return self.groesse[0]

        def get_height(self):
            return self.groesse[1]

        def get_data(self):
            return np.full(self.groesse[0] * self.groesse[1], 3000, np.uint16).tobytes()

        def get_depth_scale(self):
            return 0.1

        def get_global_timestamp_us(self):
            return int(1e6 * (echte.time.time() - 0.040))

        def has_metadata(self, art):
            return art == 'e'

        def get_metadata_value(self, art):
            return zustand['zahlen'][7]

    class Leitung:
        def __init__(self, geraet):
            self.groesse = None

        def get_stream_profile_list(self, sensor):
            profile = tiefen if sensor == 'd' else [Profil((848, 530), 15, zustand['farbe'])] if zustand['farbe'] else []
            return SimpleNamespace(get_count=lambda: len(profile), get_stream_profile_by_index=lambda k: profile[k])

        def start(self, einstellung):
            zustand['offen'] += 1
            self.groesse = einstellung.profile[0].groesse

        def stop(self):
            zustand['offen'] -= 1

        def wait_for_frames(self, frist):
            return Bild(self.groesse) if zustand.get('sendet', True) else None

    class Einstellung:
        def __init__(self):
            self.profile = []

        def enable_stream(self, profil):
            self.profile.append(profil)
    geraet = SimpleNamespace(
        get_device_info=lambda: SimpleNamespace(get_name=lambda: 'Orbbec Gemini 305', get_firmware_version=lambda: '1.0.70', get_connection_type=lambda: 'USB3.2',
                                                get_vid=lambda: 0x2bc5, get_pid=lambda: 0x0840, get_serial_number=lambda: 'GEHEIM'),
        get_current_preset_name=lambda: zustand['jetzt'], get_depth_work_mode=lambda: SimpleNamespace(name='x'),
        load_preset=lambda name: zustand.update(jetzt=name) if zustand['nimmt'] else None,
        get_available_preset_list=lambda: Liste(['Default', 'Close Range Dual Color', STRENG, NAH, 'High Accuracy']),
        get_baseline=lambda: SimpleNamespace(baseline=18.0), get_int_property=lambda n: zustand['zahlen'][n],
        set_int_property=lambda n, wert: zustand['zahlen'].update({n: wert}))
    kontext = type('Context', (), {'set_logger_level': staticmethod(lambda stufe: None), 'query_devices': lambda self: SimpleNamespace(
        get_count=lambda: zustand['kameras'], get_device_by_index=lambda k: geraet)})
    ob = SimpleNamespace(Context=kontext, Pipeline=Leitung, Config=Einstellung, OBError=type('OBError', (Exception,), {}),
                         OBLogLevel=SimpleNamespace(ERROR=3), OBFormat=SimpleNamespace(Y16='Y16', YUYV='YUYV', MJPG='MJPG'),
                         OBSensorType=SimpleNamespace(DEPTH_SENSOR='d', COLOR_SENSOR='c'),
                         OBFrameMetadataType=SimpleNamespace(EXPOSURE='e', GAIN='g'),
                         OBPropertyID=SimpleNamespace(OB_PROP_CURRENT_DISP_SEARCH_RANGE_MODE_INT=9, OB_PROP_IR_AE_MAX_EXPOSURE_INT=7))
    monkeypatch.setitem(sys.modules, 'pyorbbecsdk', ob)
    return zustand


def test_images_come_in_metres_and_the_stream_ends(paket):
    g = echte.Gemini()
    linse, bilder, takt = g.bilder(echte.FEIN, 4)
    assert (linse.breite, linse.hoehe, linse.fx, linse.cx) == (1280, 800, 660.0, 639.0) and bilder.shape == (4, 800, 1280)
    assert np.allclose(bilder, 0.300) and takt['verzug_ms'] == pytest.approx(40, abs=15)
    assert takt['suchbereich'] == 256 and paket['offen'] == 0 and (takt['exposure'], takt['gain']) == (30458, None)
    with g.belichtung(190000):
        assert g.bilder(echte.FEIN, 2, 15)[2]['exposure'] == 190000
    assert paket['zahlen'][7] == 30458
    with g.belichtung(None):
        assert paket['zahlen'][7] == 30458
    strom = g.strom(echte.GROB)
    next(strom)
    assert paket['offen'] == 1
    strom.close()
    assert paket['offen'] == 0


@pytest.mark.parametrize('farbe, art', [('YUYV', 'image/bmp'), ('MJPG', 'image/jpeg'), ('', None)])
def test_the_preview_shows_colour_and_depth(paket, farbe, art):
    paket['farbe'] = farbe
    vorschau = echte.Gemini().vorschau()
    linse, tiefe_, bild = next(vorschau)
    assert (linse.breite, linse.hoehe) == echte.GROB and tiefe_.shape == (530, 848) and np.allclose(tiefe_, 0.3) and paket['offen'] == 1
    vorschau.close()
    assert paket['offen'] == 0 and (bild is None) == (art is None)
    if art == 'image/bmp':
        kopf, breite, hoehe = bild[1][:2], *struct.unpack('<ii', bild[1][18:26])
        punkte = np.frombuffer(bild[1][54:], np.uint8).reshape(530, 848, 3)
        assert (bild[0], kopf, breite, hoehe, len(bild[1])) == (art, b'BM', 848, 530, struct.unpack('<I', bild[1][2:6])[0])
        assert np.abs(punkte[100, 100].astype(int) - [0, 0, 254]).max() < 3 and punkte[100, 700].tolist() == [128, 128, 128]     # blau, grün, rot
    elif art:
        assert bild == (art, b'\xff\xd8JPEG')


def test_it_never_tells_the_serial_number(paket):
    g = echte.Gemini()
    assert 'GEHEIM' not in json.dumps([g.angaben(), g.werkswerte()]) and g.angaben()['firmware'] == '1.0.70'
    assert g.werkswerte()['tiefe_1280x800']['fx'] == 660.0


def test_it_finds_the_setting_for_the_near_range_and_puts_the_old_one_back(paket, monkeypatch):
    g = echte.Gemini()
    assert g.fuer_die_naehe() == NAH and g.suchbereich() == 256
    g.waehlen(NAH)
    assert paket['jetzt'] == NAH
    g.schliessen()
    assert paket['jetzt'] == 'Default'
    paket['nimmt'] = False
    monkeypatch.setattr(echte, 'WECHSEL_S', 0.05)
    with pytest.raises(echte.KeineKamera, match='nimmt die Einstellung'):
        g.waehlen(NAH)


def test_what_is_missing_is_said_plainly(paket, monkeypatch):
    paket['kameras'] = 0
    with pytest.raises(echte.KeineKamera, match='Ich finde keine Kamera'):
        echte.Gemini()
    paket.update(kameras=1, sendet=False)
    monkeypatch.setattr(echte, 'FRIST_S', 0.05)
    with pytest.raises(echte.KeineKamera, match='keine Bilder'):
        echte.Gemini().bilder(echte.GROB, 2)
    assert paket['offen'] == 0
    with pytest.raises(echte.KeineKamera, match='kein Tiefenbild'):
        next(echte.Gemini().strom((640, 400)))
