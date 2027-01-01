"""Studie zur Greifkraft (M4): Wie fest muss der Greifer zudrücken, und was ändern Reibwert, Masse und Steifigkeit?

  ros2 run roboterarm_mujoco studie                    rechnet alles auf mehreren Kernen, gibt Tabellen aus
  ros2 run roboterarm_mujoco studie --json werte.json  schreibt die Zahlen dazu in eine Datei

Je Fall sucht sie die kleinste Kraft je Finger, bei der der Gegenstand im Griff höchstens 1 mm rutscht:

  anheben   30 mm gerade hoch, 1 s halten
  tragen    anheben, in die Haltung „Tragen am Tisch“ und zurück über den Platz, wie in ablauf_greifen.py

Gefahren wird mit den Profilen der Bahnplanung: gerade 0,025 m/s, sonst 0,4 rad/s. Die Kraft stellt die Spindel
genau ein, ohne den Servo und sein Kraftmodell. Kein ROS, kein Treiber, keine Hardware.

Dazu der Stromausfall am Tisch: Der Arm hält eine Haltung, dann ist der Motorstrom weg. Was trifft zuerst worauf,
wann und wie schnell? Die Attrappe kennt keinen Tisch, dort fällt der Arm hindurch.

Reibwert, Massen und Steifigkeit sind Annahmen aus greifer.yaml. Sind sie am echten Greifer gemessen, rechnet
dieselbe Studie mit den neuen Werten.
"""
import argparse
import copy
import json
import math
import multiprocessing

import numpy as np

G = 9.81
PLATZ = (0.44, -0.05)                                   # greifbar laut Griffkarte der Planung
DREHUNG = {'dose': 0.0, 'becher': 0.0, 'schachtel': math.pi / 2}
TRAGEN_AM_TISCH = np.radians([-55, 88, 134, 107, 161, 41])      # contracts/gelenke.md, wie in ablauf_greifen.py
HUB_M = 0.03
GERADE = (0.025, 0.05)                                  # m/s und m/s²: 0,25 der Grenzen für gerade Bahnen
GELENK = (0.4, 0.8)                                     # rad/s und rad/s²: 0,8 der Gelenkgrenzen von MoveIt
RUTSCHEN_MM = 1.0
VORGABE_N = 20.0
# Fälle: Name, Reibwert, Faktor auf die Masse, Steifigkeit je Finger in N/mm. None: aus greifer.yaml
# Die Reibwerte umfassen, was für Silikon mit Shore A 32 in Frage kommt (docs/mujoco_bericht.md, Silikonbacken): 0,12 ist
# für die schmalen Stege an einer Dose gerechnet, 0,26 bis 0,45 sind auf Stahl gemessen, 0,6 nur bei kleinem Druck.
FAELLE = [('Vorgabe', None, 1.0, None),
          ('Reibwert 0,12', 0.12, 1.0, None), ('Reibwert 0,4', 0.4, 1.0, None), ('Reibwert 0,6', 0.6, 1.0, None),
          ('Masse −30 %', None, 0.7, None), ('Masse +30 %', None, 1.3, None),
          ('12 N/mm', None, 1.0, 12.0), ('48 N/mm', None, 1.0, 48.0),
          ('ungünstig: Reibwert 0,12 und Masse +30 %', 0.12, 1.3, None)]

# Stromausfall: Name, Haltung in Grad, was die Hand trägt
AUSFAELLE = [('Bereit', (0, 35, 0, 90, 90, -20), None), ('Kamera vorn', (0, 0, 0, 50, 90, 0), None),
             ('Tragen am Tisch', (-55, 88, 134, 107, 161, 41), None),
             ('Tragen am Tisch mit Dose', (-55, 88, 134, 107, 161, 41), 'dose')]
TEILE = {'arm_link1': 'Segment 1', 'arm_link2': 'Segment 2', 'arm_link3': 'Segment 3', 'arm_link4': 'Segment 4',
         'arm_link5': 'Segment 5', 'arm_link6': 'Hand', 'arm_finger_1': 'Finger', 'arm_finger_2': 'Finger'}

_quellen = None


def quellen():
    """Konfiguration, URDF, sim.yaml, greifer.yaml und mujoco.yaml, je Prozess einmal geladen."""
    global _quellen
    if _quellen is None:
        import xacro
        import yaml
        from roboterarm_robstride import joints

        from . import modell
        from .greifer import lade_greifer_cfg
        urdf = modell._paket_verzeichnis('roboterarm_description') / 'urdf' / 'roboterarm.urdf.xacro'
        sim = modell._paket_verzeichnis('roboterarm_sim') / 'config' / 'sim.yaml'
        _quellen = (joints.load(), xacro.process_file(str(urdf)).toxml(), yaml.safe_load(sim.read_text(encoding='utf-8')),
                    lade_greifer_cfg(), modell.lade_werte())
    return _quellen


def werte_fuer(fall):
    """greifer.yaml und mujoco.yaml mit den geänderten Annahmen eines Falls. Ein Reibwert gilt für alle Gegenstände."""
    _name, mu, masse, steif = fall
    greifer, werte = copy.deepcopy(quellen()[3]), copy.deepcopy(quellen()[4])
    a = greifer['attrappe']
    if mu:
        a['reibwert'], a['reibwert_je_art'] = mu, {}
    a['massen_kg'] = {art: m * masse for art, m in a['massen_kg'].items()}
    if steif:
        # Die Ersatzmasse wächst mit, sonst käme Eigenfrequenz mal Zeitschritt über 0,5 und die Rechnung schwänge.
        werte['finger']['ersatzmasse_kg']['wert'] *= max(1.0, steif / a['steifigkeit_n_mm'])
        a['steifigkeit_n_mm'] = steif
    return greifer, werte


def regel(greifer, art):
    """Mindestkraft je Finger nach der Regel der Attrappe, 2·µ·F ≥ m·g."""
    from roboterarm_greifer.attrappe import reibwert
    return greifer['attrappe']['massen_kg'][art] * G / (2 * reibwert(greifer, art))


def fahre(stand, weg, tempo, laenge):
    """Weg mit Trapezprofil abfahren. weg: Stützpunkte in gleichen Abständen, laenge und tempo in derselben Einheit."""
    v, a = tempo
    hoch = v / a
    if laenge < v * hoch:                                       # zu kurz für volles Tempo
        hoch = math.sqrt(laenge / a)
    dauer = laenge / (a * hoch) + hoch
    punkte = np.array([stand.soll] + [np.asarray(q, float) for q in weg])
    stellen = np.linspace(0.0, 1.0, len(punkte))
    for k in range(1, int(round(dauer * 1000)) + 1):
        t = k / 1000.0
        if t < hoch:
            s = a * t * t / 2
        elif t < dauer - hoch:
            s = a * hoch * (t - hoch / 2)
        else:
            s = laenge - a * max(0.0, dauer - t) ** 2 / 2
        stand.soll = np.array([np.interp(s / laenge, stellen, punkte[:, i]) for i in range(punkte.shape[1])])
        stand.schritt()


def vor_dem_griff(art, fall):
    """Welt mit einem Gegenstand auf dem Tisch, die offene Hand steht darum. Gibt Welt, Prüfstand und Wege zurück."""
    from .greifer import MujocoWelt
    from .pruefstand import Pruefstand
    config, urdf, sim, _greifer, _werte = quellen()
    greifer, werte = werte_fuer(fall)
    welt = MujocoWelt(config, urdf, sim, netze=False, werte=werte, greifer_cfg=greifer)
    welt.place([[art, 'ziel', *PLATZ, DREHUNG[art]]])
    stand = Pruefstand(welt)
    wege = stand.griff_fuer('ziel', heben=HUB_M)
    welt.q[:] = wege['vorgriff'][-1]
    welt.aktualisieren()
    stand.freigeben()
    stand.servo_ein()
    stand.oeffne()
    stand.fahre(wege['anfahrt'], 1.0)
    return welt, stand, wege


def im_griff(welt):
    """Mitte des Gegenstands im Rahmen des Greifpunkts, m."""
    return (np.linalg.inv(welt.greiflage()) @ np.append(welt.lage('ziel')[:3, 3], 1.0))[:3]


def rutschen(art, fall, kraft, tragen):
    """Greift mit kraft N je Finger, hebt an und trägt auf Wunsch. Größter Weg im Griff in mm, 99 wenn verloren."""
    welt, stand, wege = vor_dem_griff(art, fall)
    stand.spanne(kraft)
    vorher, groesste = im_griff(welt), [0.0]

    def merken():
        if stand._takt % 20 == 0:
            groesste[0] = max(groesste[0], 1000 * float(np.linalg.norm(im_griff(welt) - vorher)))
    stand.bei_schritt = merken
    fahre(stand, wege['heben'], GERADE, HUB_M)
    stand.halte(1.0)
    if tragen and groesste[0] < 5.0:
        oben = stand.soll.copy()
        for ziel in (TRAGEN_AM_TISCH, oben):
            fahre(stand, [ziel], GELENK, float(np.abs(ziel - stand.soll).max()))
            stand.halte(0.5)
    return groesste[0] if welt.held == 'ziel' else 99.0


def stromausfall(auftrag):
    """Hält eine Haltung, schaltet den Motorstrom ab und rechnet 5 s weiter. Der Greifer bleibt, wie er ist."""
    import mujoco

    from . import modell
    from .greifer import MujocoWelt
    from .pruefstand import Pruefstand
    name, haltung, art = auftrag
    haltung = np.radians(haltung)
    if art:
        welt, stand, wege = vor_dem_griff(art, FAELLE[0])
        stand.greife(VORGABE_N)
        fahre(stand, wege['heben'], GERADE, HUB_M)
        fahre(stand, [haltung], GELENK, float(np.abs(haltung - stand.soll).max()))
    else:
        config, urdf, sim, _greifer, _werte = quellen()
        welt = MujocoWelt(config, urdf, sim, start=haltung, netze=False)
        stand = Pruefstand(welt)
        stand.freigeben()
    stand.halte(1.0)
    m, d = welt.model, welt.data
    vorher = im_griff(welt) if art else None
    teil = {m.body(k).id: v for k, v in TEILE.items()}
    if art:
        teil[m.body(welt.objects['ziel'].koerper).id] = art.capitalize()
    welt.set_power(False)
    beginn, treffer, schnellste, ruhig = welt.time, [], 0.0, None
    for _ in range(5000):
        welt.step(0.001)
        schnellste = max(schnellste, float(np.linalg.norm(d.cvel[m.body(modell.GREIFPUNKT).id][3:])))
        if ruhig is None and np.abs(welt.qd).max() < 0.02:
            ruhig = welt.time - beginn
        elif np.abs(welt.qd).max() >= 0.02:
            ruhig = None
        for i in range(d.ncon):
            g = [int(d.contact.geom1[i]), int(d.contact.geom2[i])]
            for eigen, fremd in (g, g[::-1]):
                quader = m.geom(fremd).name
                if m.geom_bodyid[eigen] in teil and quader.startswith(modell.SZENE):
                    paar = (teil[m.geom_bodyid[eigen]], quader[len(modell.SZENE):].replace('koerper_', ''))
                    if paar not in [x[0] for x in treffer]:
                        v = np.zeros(6)                         # Drehung und Geschwindigkeit des Körpers am Kontaktpunkt
                        mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_GEOM, eigen, v, 0)
                        punkt = v[3:] + np.cross(v[:3], d.contact.pos[i] - d.geom_xpos[eigen])
                        normale = d.contact.frame[i][:3]
                        treffer.append((paar, welt.time - beginn, abs(float(punkt @ normale))))
    weg = 1000 * float(np.linalg.norm(im_griff(welt) - vorher)) if art else None
    return dict(haltung=name, treffer=treffer, ruhe_s=ruhig, ende_deg=[round(math.degrees(v), 1) for v in welt.q],
                gehalten=welt.held == 'ziel' if art else None, gerutscht_mm=weg)


def suche(auftrag, grenze_mm=RUTSCHEN_MM):
    """Kleinste Kraft je Finger auf 1 % genau. auftrag: (Art, Fall, tragen)."""
    art, fall, tragen = auftrag
    mindest = regel(werte_fuer(fall)[0], art)
    unten, oben = 0.7 * mindest, 1.3 * mindest
    while rutschen(art, fall, oben, tragen) > grenze_mm:
        unten, oben = oben, 1.4 * oben
        if oben > 6 * mindest:
            return art, fall[0], tragen, mindest, None
    while oben - unten > 0.01 * mindest:
        mitte = (unten + oben) / 2
        if rutschen(art, fall, mitte, tragen) > grenze_mm:
            unten = mitte
        else:
            oben = mitte
    return art, fall[0], tragen, mindest, oben


def main():
    parser = argparse.ArgumentParser(description='Studie zur Greifkraft in MuJoCo. Nur Simulation, ohne ROS.')
    parser.add_argument('--json', metavar='DATEI', help='die Zahlen auch als JSON schreiben')
    parser.add_argument('--kerne', type=int, default=max(1, multiprocessing.cpu_count() // 2))
    args = parser.parse_args()
    auftraege = [(art, fall, tragen) for art in DREHUNG for fall in FAELLE for tragen in (False, True)]
    with multiprocessing.get_context('spawn').Pool(args.kerne) as pool:
        spaeter = pool.map_async(stromausfall, AUSFAELLE, chunksize=1)
        ergebnis = pool.map(suche, auftraege, chunksize=1)
        ausfaelle = spaeter.get()
    tabelle = {}
    for art, name, tragen, mindest, kraft in ergebnis:
        tabelle.setdefault((name, art), {'regel': mindest})['tragen' if tragen else 'anheben'] = kraft
    print('Kleinste Kraft je Finger in N, die hält (höchstens 1 mm Rutschen), und Reserve der Vorgabe von 20 N\n')
    print('| Fall | Gegenstand | Regel | anheben | tragen | Reserve bei 20 N |\n| --- | --- | --- | --- | --- | --- |')
    for (name, art), z in sorted(tabelle.items(), key=lambda x: [f[0] for f in FAELLE].index(x[0][0])):
        zeile = [f'{z[k]:.2f}'.replace('.', ',') if z.get(k) else 'hält nicht' for k in ('regel', 'anheben', 'tragen')]
        reserve = f'{VORGABE_N / z["tragen"]:.1f}-fach'.replace('.', ',') if z.get('tragen') else '-'
        print(f'| {name} | {art.capitalize()} | ' + ' | '.join(zeile) + f' | {reserve} |')
    print('\nStromausfall am Tisch\n\n| Haltung | trifft zuerst | nach | Tempo | in Ruhe nach | Gegenstand |')
    print('| --- | --- | --- | --- | --- | --- |')
    for a in ausfaelle:
        (was, worauf), wann, tempo = a['treffer'][0] if a['treffer'] else (('nichts', ''), None, None)
        zellen = [f'{was} auf {worauf.capitalize()}' if worauf else 'nichts', f'{wann:.2f} s' if wann else '-',
                  f'{tempo:.2f} m/s' if wann else '-', f'{a["ruhe_s"]:.1f} s' if a['ruhe_s'] else 'nicht in 5 s',
                  '-' if a['gehalten'] is None else
                  (f'bleibt im Griff, rutscht {a["gerutscht_mm"]:.1f} mm' if a['gehalten'] else 'verloren')]
        print(f'| {a["haltung"]} | ' + ' | '.join(z.replace('.', ',') for z in zellen) + ' |')
    if args.json:
        kraefte = [dict(art=a, fall=n, tragen=t, regel_n=m, kraft_n=k) for a, n, t, m, k in ergebnis]
        with open(args.json, 'w', encoding='utf-8') as f:
            json.dump({'greifkraft': kraefte, 'stromausfall': ausfaelle}, f, indent=1, ensure_ascii=False)


if __name__ == '__main__':
    main()
