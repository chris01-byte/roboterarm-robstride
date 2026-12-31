# Kameratest: die Handkamera am Stativ

Prüft die Orbbec Gemini 305 an echten Dingen, bevor sie an den Arm kommt (Meilensteine A8 und C2). Es bewegt sich nichts, und es braucht weder ROS noch den Arm. Das Programm misst mit demselben Verfahren wie der Arm (`roboterarm_nachmessen.messen`) und vergleicht mit dem Zollstock.

![Aufbau](aufbau.png)

## So geht es

Du brauchst: die Kamera mit USB-Kabel, ein Stativ, einen Zollstock, eine Zeitung, dazu Dose, Flasche, Becher und Schachtel. Es dauert etwa 15 Minuten.

1. Kamera aufstellen wie im Bild. Unten hat sie ein normales Fotogewinde (1/4 Zoll). Schutzfolie ab, Licht an. Das Kabel direkt an den Rechner, möglichst USB 3.
2. Auf dem Mac das Programm „Terminal“ öffnen, diese Zeile hineinkopieren und Enter drücken. Unter Linux geht es genauso.

```bash
mkdir -p ~/kameratest-programm && curl -L https://github.com/chris01-byte/roboterarm-robstride/archive/refs/heads/main.tar.gz | tar xz -C ~/kameratest-programm --strip-components 1 && bash ~/kameratest-programm/tools/kameratest/start.sh
```

3. Es fragt einmal nach dem Passwort des Rechners, denn sonst gibt macOS die Kamera nicht frei. Dann sagt es jeden Schritt an.
   Im Browser geht ein **Livebild** auf, mit einem Kreuz dort, wo die Dinge hinkommen. Darüber steht, ob die Kamera richtig steht und wohin ein Gegenstand noch muss. Nur dieser Rechner kommt an das Bild, und es wird nicht gespeichert.
4. Am Ende liegen zwei Dateien in `~/kameratest`: der Bericht (`.json`) und die Tiefenbilder (`.npz`, unter 20 MB). Farbbilder speichert es keine. Beide gehören nicht ins Repo.

## Lichttest

Wie dunkel darf es werden, und hilft eine Lampe neben der Kamera? Dafür gibt es einen eigenen kurzen Test von etwa 5 Minuten, ohne Zollstock und ohne genaues Ausrichten: dieselbe Zeile, am Ende mit ` licht`. Kamera und Dinge bleiben stehen, nur das Licht ändert sich: hell, wie abends, dunkel, dunkel mit Taschenlampe. Was die Kamera bei hellem Licht misst, gilt als richtig.

| Name | Einstellung |
| --- | --- |
| `streng` | „Close Range High Accuracy“: lässt lieber eine Lücke, als etwas Falsches zu melden |
| `normal` | „Close Range Default“ |
| `lang` | dasselbe mit 5 statt 30 Bildern je Sekunde, dafür bis zu 0,19 s Belichtung. Beim Messen steht der Arm still |

## Was es misst

| Was | Gut, wenn | Wofür |
| --- | --- | --- |
| Dein Tisch, so wie er ist | sie misst 90 % davon richtig | Sie hat kein eigenes Licht und braucht ein Muster. Reicht der Tisch nicht, kommt für den Rest eine Zeitung darunter |
| Bilder je Sekunde, Verzug der Aufnahmezeit | mindestens 14 je Sekunde | Kabel und Anschluss, später der Treiber (A8) |
| Rauschen von Bild zu Bild | höchstens 1 mm bei 20 cm, 5,3 mm bei 46 cm | Damit rechnet die Simulation (`nachmessen.yaml`) |
| Ebene: Ist der Tisch auch im Bild flach? | auf 2 mm bei 25 cm, 6,8 mm bei 46 cm | Was 6 mm über der Platte liegt, hält der Arm für einen Gegenstand |
| Breite und Höhe von Dose, Flasche, Becher, Schachtel | auf 10 mm wie mit dem Zollstock | C2. Die Kamera steht hier doppelt so weit weg wie am Arm, dort sind es 5 mm |
| Maßstab aus allen Höhen | auf 1,5 % | Der Arm verträgt 1 %, der Zollstock ist auf etwa 0,5 % genau |
| Wie nah etwas sein darf | ab 60 mm | Die Finger stehen 5 bis 12 cm vor der Kamera |

Nur für die Auswertung hinterher: Punkte in der Luft neben dem Gegenstand (der Arm hielte sie für Hindernisse), Lücken an seinem Rand, wie viel von seiner Seite zu sehen ist, und die Werkswerte der Linsen für die Kalibrierung (B2).

Jede Messung läuft dreimal, damit klar ist, was der Arm nehmen soll:

| Name | Voreinstellung der Kamera | Auflösung |
| --- | --- | --- |
| `fein` | „Close Range Default“, nur mit einer Einstellung für die Nähe misst sie ab 5 cm | 1280 × 800, danach richtet sich das Urteil |
| `grob` | dieselbe | 848 × 530 |
| `fern` | die, mit der sie startet | 1280 × 800 |

Durchsichtige Gläser sind nicht dabei (Entscheidung des Besitzers vom 30.12.2026).

## Aufbau des Programms

| Datei | Aufgabe |
| --- | --- |
| `__main__.py` | Das Gespräch, Schritt für Schritt, und das Urteil |
| `licht.py` | Der Lichttest |
| `kamera.py` | Liest die Kamera über `pyorbbecsdk2` 2.1.4 von Orbbec (Apache 2.0, wird beim Start von PyPI geladen, nichts davon liegt hier). Es wechselt nur zwischen Voreinstellungen, die sie mitbringt, und stellt am Ende die alte wieder her. Die Firmware bleibt, und die Seriennummer steht in keinem Bericht |
| `livebild.py` | Zeigt im Browser, was die Kamera sieht, solange die Person etwas einrichtet. Geht es nicht, läuft der Test ohne |
| `auswerten.py` | Lage der Kamera aus dem Tisch, Messen, Rauschen, Lücken, Punkte in der Luft. Ohne Kamera |
| `test/test_kameratest.py` | Prüfungen mit künstlichen Tiefenbildern, auch von glatten Flächen, einer nachgebildeten Person und einem nachgebildeten Programmpaket |

**Geprüft** ist es so und mit dem echten Programmpaket ohne angeschlossene Kamera. An der wirklichen Kamera lief es noch nicht.

**Quelle** für die Angaben zur Kamera: [Datenblatt V1.0](https://new-orbbec3d-s3.s3.amazonaws.com/wp-content/uploads/2026/01/06031142/Orbbec_Gemini-305-Datasheet-V1.0_20260105.pdf), Abschnitte 4.4 (Bilder je Anschluss), 4.8 (Nähe) und 5.1 (Genauigkeit).
