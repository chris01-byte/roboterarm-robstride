# roboterarm_kalibrierung

Kalibrierung des Arms mit der Handkamera Gemini 305, Abschnitt B des Masterplans. Die Kamera sieht ein ChArUco-Brett an der Wand aus 24 Lagen. Daraus rechnet das Paket den Sitz der Kamera am Greifer und die Nullpunkte von J2 bis J5.

Stand: in der Simulation geprüft. Am echten Arm ist noch nichts aufgenommen.

## Inhalt

| Pfad | Inhalt |
| --- | --- |
| `config/kalibrierung.yaml` | Brett, Kamera, Lage des Wandbretts, Aufnahme, Größe der künstlichen Fehler |
| `config/lagen_wand.yaml` | Die 24 Aufnahmelagen. Erzeugte Datei. |
| `roboterarm_kalibrierung/modell.py` | Armmodell mit Nullpunkten und Kamerasitz, inverse Kinematik |
| `roboterarm_kalibrierung/ausgleich.py` | Ausgleichsrechnung: 16 Unbekannte aus den Ecken aller Lagen |
| `roboterarm_kalibrierung/lagen.py` | Sucht Aufnahmelagen und wählt 24 möglichst verschiedene aus |
| `roboterarm_kalibrierung/kuenstlich.py` | Künstliche Daten mit eingebauten Fehlern, Genauigkeit des Griffs |
| `roboterarm_kalibrierung/bild.py` | Zeichnet Kamerabilder des Bretts und findet die Ecken, mit OpenCV |
| `roboterarm_kalibrierung/datei.py` | Kalibrierdatei schreiben und lesen, die alte bleibt als Rückfall |
| `roboterarm_kalibrierung/aufnahme.py` | Lagen anfahren, Bilder aufnehmen, Ecken mitteln |
| `roboterarm_kalibrierung/kalibrieren_node.py` | Das Programm für B4 und B5, Knoten `kalibrieren` |
| `roboterarm_kalibrierung/kamera_node.py` | Kamera-Attrappe für die Simulation, Knoten `gemini_attrappe` |
| `test/test_kalibrierung.py` | 13 Prüfungen, ohne ROS und ohne Hardware, eine davon mit OpenCV |

## Was die Rechnung bestimmt

| Größe | Bestimmt | Bemerkung |
| --- | --- | --- |
| Sitz der Kamera am Greifer | ja, 6 Werte | |
| Lage des Bretts | ja, 6 Werte | |
| Nullpunkte J2, J3, J4, J5 | ja | |
| Nullpunkt J1 | nein | steckt in der Brettlage, für den Griff aus der Handkamera ohne Belang |
| Nullpunkt J6 | nein | steckt im Kamerasitz. Er verschiebt aber den Greifpunkt gegenüber der Kamera: 0,2° sind 0,7 mm an der Fingerspitze. Deshalb braucht J6 die mechanische Ausrichtung aus B1. |

Die Kalibrierdatei bleibt auf dem Roboter, Vorgabe `~/.ros/roboterarm/kalibrierung.yaml`. Eine neue Datei lässt die alte als `kalibrierung.<Zeit>.alt.yaml` daneben liegen. Die Nullpunkte gelten so: wahrer Winkel = gemeldeter Winkel + Wert. Sie gehören später als `position_offset` in den Treiber. Dieser Schritt ist eine eigene Änderung und noch nicht gemacht.

## Wandbrett

ChArUco, 8 × 6 Felder zu 25 mm, also 200 × 150 mm, Wörterbuch DICT_4X4_50, 35 innere Ecken.

Die Lage ist mit `tools/kalibrierung/studie.py` gewählt. Für jede Lage: alle Kameraziele aus 3 Abständen, 4 Neigungen, 8 Seiten und 8 Drehungen, davon die brauchbaren, 24 ausgewählt, dann 8 Durchläufe mit zufälligen eingebauten Fehlern.

| Wand vor der Schulter | Brettmitte über Boden | brauchbare Lagen | Fingerspitze quer, Mittel | 95 % |
| --- | --- | --- | --- | --- |
| **0,60 m** | **1,00 m** | **91** | **0,64 mm** | **1,25 mm** |
| 0,60 m | 1,13 m | 76 | 0,77 mm | 1,58 mm |
| 0,70 m | 0,90 m | 88 | 0,70 mm | 1,30 mm |
| 0,70 m | 1,00 m | 88 | 0,82 mm | 1,39 mm |
| 0,70 m | 1,13 m | 59 | 0,64 mm | 1,08 mm |
| 0,70 m, 15 cm nach außen | 1,00 m | 83 | 0,78 mm | 1,20 mm |
| 0,80 m | 1,00 m | 18 | 1,39 mm | 2,75 mm |
| 0,80 m | 1,13 m | 15 | 1,18 mm | 2,59 mm |
| 0,50 m | 1,00 m | 0 | – | – |

Gewählt: 0,60 m vor der Schulter, Brettmitte 1,00 m über dem Boden bei ganz oben stehendem Hub. Mit dem Armmodell vom 01.01.2027 sind die 24 Lagen nachgeprüft und bleiben: Sie sind frei, das Brett liegt ganz im Bild, und die Fingerspitze trifft quer auf 0,65 mm (120 Ziehungen, quadratisches Mittel). Eine neue Auswahl mit `lagen_erzeugen.py` war mit 0,78 mm schlechter. Bei 0,50 m müsste der Ellenbogen weiter als 120° einknicken, bei 0,80 m reicht der Arm kaum noch.

Angenommen ist dabei: Ecken 0,2 px nach Mittelung über 8 Bilder, Gelenkwinkel 0,03°, Spiel an J2 ±0,05°, Nullpunkte J2 bis J5 ±0,5°, Kamerasitz ±5 mm und ±1,5°, J1 und J6 ±0,2° nach B1. Die Werte „quer“ gelten quer zur Greifrichtung. Der Tiefenfehler der Gemini selbst ist nicht enthalten, er wirkt vor allem längs der Greifrichtung.

## Künstliche Bilder

`bild.py` zeichnet das Brett mit OpenCV so, wie die Kamera es aus einer Lage sähe, mit Unschärfe und Bildrauschen, und findet die Ecken darin wieder. Gegen die bekannte wahre Lage gemessen:

| OpenCV | Schnittstelle | Ecken gefunden | Fehler |
| --- | --- | --- | --- |
| 4.6, Ubuntu 24.04 | ältere | 34 bis 35 von 35 | 0,03 px, ohne Verschiebung |
| 5.1 | neuere | 34 bis 35 von 35 | 0,04 px, ohne Verschiebung |

Die ältere Schnittstelle allein liegt um gut einen halben Bildpunkt daneben. `bild.py` sucht die Ecken deshalb danach noch einmal fein nach. Echte Bilder werden schlechter sein: Optik, Licht und Druck fehlen hier.

## Prüfen

```bash
pytest src/roboterarm_kalibrierung/test
```

Der ganze Ablauf in der Simulation steht in `roboterarm_bringup`, siehe dort `kalibrierung_sim.launch.py` und `test/ablauf_kalibrierung.py`.

## Neu erzeugen

Nach einer Änderung am Arm, an der Brettlage oder an der Szene:

```bash
python3 tools/kalibrierung/studie.py 0.60,1.00,0
```

```bash
python3 tools/kalibrierung/lagen_erzeugen.py src/roboterarm_kalibrierung/config/lagen_wand.yaml
```

## Am echten Arm

```bash
ros2 run roboterarm_kalibrierung kalibrieren --ros-args -p image_topic:=/camera/color/image_raw
```

Das Programm bewegt den Arm. Es startet nur, wenn der Bahnregler schon aktiv ist, also nach der Freigabe durch eine anwesende Person. Es selbst gibt nichts frei. Vorher nötig: B1 (Nullpunkte mechanisch) und B2 (Brett und Kamera geprüft, echte Kamerawerte in `kalibrierung.yaml`).
