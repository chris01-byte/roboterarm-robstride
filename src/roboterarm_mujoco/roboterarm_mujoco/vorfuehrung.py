"""Vorführung ohne ROS: Der Arm greift Dose, Becher und Schachtel. Reibung und Kontakt rechnet MuJoCo.

  ros2 run roboterarm_mujoco vorfuehrung                      Fenster in Echtzeit, bis es zugeht
  ros2 run roboterarm_mujoco vorfuehrung --video griff.mp4    ein Durchgang als Video statt Fenster, mit ffmpeg

Nur zum Ansehen. Es ist kein Bus, kein Treiber und keine Hardware beteiligt, die Bewegung macht pruefstand.py.
Die grünen Pfeile sind die Kontaktkräfte. Am Ende verliert der Arm die Schachtel mit Absicht.
"""
import argparse
import math
import os
import subprocess
import threading
import time

# Art: x, y in m im Rahmen des Arms, Drehung in Grad. Greifbar laut Griffsuche mit 80 mm Hub.
PLAETZE = {'dose': (0.46, 0.0, 0.0), 'becher': (0.44, 0.20, 0.0), 'schachtel': (0.44, -0.20, 90.0)}
KRAFT_N, HUB_M, OEFFNUNG_M = 20.0, 0.08, 0.085
BLICK = {'blick': (0.38, 0.0, -0.24), 'abstand': 1.05, 'azimut': 145.0, 'hoehe': -20.0}
LINKS = '\n'.join(['Gegenstand', 'Zustand', 'Kraft je Finger', 'Servostrom', 'Weite der Backen', 'Hub', 'Zeit'])
BILDRATE = 30


class Zu(Exception):
    """Das Fenster ist zu, die Vorführung endet."""


def lade_welt():
    import xacro
    import yaml
    from roboterarm_robstride import joints

    from . import modell
    from .greifer import MujocoWelt
    urdf = modell._paket_verzeichnis('roboterarm_description') / 'urdf' / 'roboterarm.urdf.xacro'
    sim = modell._paket_verzeichnis('roboterarm_sim') / 'config' / 'sim.yaml'
    return MujocoWelt(joints.load(), xacro.process_file(str(urdf)).toxml(), yaml.safe_load(sim.read_text(encoding='utf-8')))


class Vorfuehrung:
    def __init__(self, welt):
        from .pruefstand import Pruefstand
        self.welt, self.stand, self.art = welt, Pruefstand(welt), 'dose'
        self.stellen()
        self.griffe = {art: self.stand.griff_fuer(art, OEFFNUNG_M, HUB_M) for art in PLAETZE}
        vor = [g['vorgriff'][-1] for g in self.griffe.values()]
        self.hin = [self.stand.umweg(a, b, OEFFNUNG_M) for a, b in zip(vor[-1:] + vor[:-1], vor)]
        welt.q[:] = vor[-1]
        welt.aktualisieren()
        self.stand.freigeben()                                 # nur die simulierten Motoren in diesem Programm
        self.stand.servo_ein()

    def stellen(self):
        self.welt.place([[art, art, x, y, math.radians(dreh)] for art, (x, y, dreh) in PLAETZE.items()])

    def texte(self):
        w, o = self.welt, self.welt.objects[self.art]
        hub = max(0.0, 1000 * (w.unterkante(self.art) - w.szene.table_top_z))
        return LINKS, '\n'.join([f'{self.art}, {w.greifer_cfg["attrappe"]["massen_kg"][o.kind]:.2f} kg', o.state,
                                 f'{w.greifer.finger_force():.1f} N', f'{1000 * w.greifer.servo.current:.0f} mA',
                                 f'{1000 * max(w.greifer.opening(), 0.0):.1f} mm', f'{hub:.0f} mm', f'{w.time:.1f} s'])

    def durchgang(self):
        p = self.stand
        self.stellen()
        for k, (art, wege) in enumerate(self.griffe.items()):
            self.art = art
            p.oeffne(OEFFNUNG_M)
            p.fahre(self.hin[k], 3.0)
            p.fahre(wege['anfahrt'], 1.5)
            p.greife(KRAFT_N)
            p.fahre(wege['heben'], 1.5)
            p.halte(1.0)
            if art == 'schachtel':
                self.welt.lose()
                p.halte(2.0)
            zurueck = (wege['anfahrt'] + wege['heben'])[-2::-1]
            p.fahre(zurueck[:len(wege['heben'])], 1.5)          # zurück auf den Tisch
            p.halte(0.3)
            p.oeffne(OEFFNUNG_M)
            p.fahre(zurueck[len(wege['heben']):] + wege['vorgriff'], 1.2)


class Fenster:
    """Nach jeder Millisekunde gerufen. Hält die Echtzeit ein und gibt dabei die Physik für die Ansicht frei."""

    def __init__(self, vorfuehrung):
        from .ansicht import Ansicht
        self.sperre = threading.Lock()
        self.ansicht = Ansicht(vorfuehrung.welt, self.sperre, vorfuehrung.texte, kraefte=True, **BLICK)
        self.sperre.acquire()
        self.beginn, self.schritte = time.monotonic(), 0

    def __call__(self):
        self.schritte += 1
        if self.schritte % 10:
            return
        self.sperre.release()
        try:
            rest = self.beginn + self.schritte / 1000.0 - time.monotonic()
            if rest < -0.1:
                self.beginn -= rest                            # hinterher: langsamer weiter, nicht aufholen
            time.sleep(max(rest, 0.0005))
        finally:
            self.sperre.acquire()
        if not self.ansicht.offen():
            raise Zu

    def schliessen(self):
        self.sperre.release()
        self.ansicht.schliessen()


class Video:
    """Nach jeder Millisekunde gerufen. Zeichnet ohne Fenster und schickt die Bilder an ffmpeg."""

    def __init__(self, vorfuehrung, datei, breite=1280, hoehe=720):
        import cv2
        import mujoco
        self.cv2, self.vorfuehrung, self.schritte = cv2, vorfuehrung, 0
        self.zeichner = mujoco.Renderer(vorfuehrung.welt.model, hoehe, breite)
        self.kamera, self.auswahl = mujoco.MjvCamera(), mujoco.MjvOption()
        self.kamera.lookat[:] = BLICK['blick']
        self.kamera.distance, self.kamera.azimuth, self.kamera.elevation = 0.75, BLICK['azimut'], BLICK['hoehe']
        self.auswahl.geomgroup[0] = 0
        self.auswahl.flags[mujoco.mjtVisFlag.mjVIS_CONTACTFORCE] = True
        self.ffmpeg = subprocess.Popen(
            ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{breite}x{hoehe}',
             '-r', str(BILDRATE), '-i', '-', '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', datei],
            stdin=subprocess.PIPE)

    def __call__(self):
        self.schritte += 1
        if self.schritte * BILDRATE % 1000 >= BILDRATE:
            return
        welt = self.vorfuehrung.welt
        welt.lenker_stellen()
        self.kamera.lookat[:] += 0.04 * (welt.greiflage()[:3, 3] - self.kamera.lookat)       # folgt der Hand
        self.zeichner.update_scene(welt.data, self.kamera, self.auswahl)
        bild = self.zeichner.render().copy()
        for i, (links, rechts) in enumerate(zip(*(t.split('\n') for t in self.vorfuehrung.texte()))):
            for text, x in ((links, 24), (rechts, 260)):
                self.cv2.putText(bild, text, (x, 40 + 28 * i), self.cv2.FONT_HERSHEY_SIMPLEX, 0.65, (30, 30, 30), 2,
                                 self.cv2.LINE_AA)
        self.ffmpeg.stdin.write(bild.tobytes())

    def schliessen(self):
        self.ffmpeg.stdin.close()
        if self.ffmpeg.wait() != 0:
            raise RuntimeError('ffmpeg hat das Video nicht geschrieben')
        self.zeichner.close()


def main():
    parser = argparse.ArgumentParser(description='Greifen in MuJoCo ansehen. Nur Simulation, ohne ROS.')
    parser.add_argument('--video', metavar='DATEI', help='einen Durchgang als Video schreiben statt ein Fenster zu öffnen')
    args = parser.parse_args()
    if args.video:
        os.environ.setdefault('MUJOCO_GL', 'egl')              # ohne Bildschirm zeichnen, vor dem ersten import mujoco
    v = Vorfuehrung(lade_welt())
    zeigen = Video(v, args.video) if args.video else Fenster(v)
    v.stand.bei_schritt = zeigen
    try:
        v.durchgang()
        while not args.video:
            v.durchgang()
    except (Zu, KeyboardInterrupt):
        pass
    finally:
        zeigen.schliessen()


if __name__ == '__main__':
    main()
