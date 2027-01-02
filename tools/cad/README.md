# Werkzeuge: von der STEP-Datei zum Armmodell

Fünf Skripte. Sie lesen nur Dateien und sprechen keine Hardware an.

| Skript | Aufgabe | Braucht |
| --- | --- | --- |
| `measure_step.py` | Liest die STEP-Datei, ordnet jedes Teil einem Glied zu und misst Achsen, Greifpunkt, Fingerspitzen und Kamera. | `cadquery-ocp`, `numpy` |
| `build_model.py` | Schreibt daraus das Modell, die Netze und die Kollisionskörper ins Paket `roboterarm_description`. | `numpy`, `fast-simplification` |
| `render_model.py` | Zeichnet das Modell in vier Stellungen nach `docs/img/armmodell.png`. | `numpy`, `matplotlib`, `xacro` |
| `massbild.py` | Zeichnet das Maßbild von vorn und von rechts, mit den Achsen und Längen aus `cad_reference.json`. | `numpy`, `matplotlib`, `xacro` |
| `grenzen_pruefen.py` | Dreht jedes Gelenk, bis sein Glied das Nachbarglied oder das übernächste berührt, in voller Auflösung der STEP-Datei, und vergleicht mit den Grenzen (A3). Etwa 10 Minuten, mit `j1,j2` als drittem Wert nur diese Gelenke. | `numpy`, `scipy` |

## Ablauf

```bash
python3 -m venv .venv
```

```bash
.venv/bin/pip install cadquery-ocp numpy fast-simplification matplotlib xacro pytest
```

```bash
.venv/bin/python tools/cad/measure_step.py hardware/cad/arm_2027-01-01.step build/arm_mess
```

```bash
.venv/bin/python tools/cad/build_model.py build/arm_mess src/roboterarm_description
```

```bash
.venv/bin/python -m pytest src/roboterarm_description/test
```

```bash
.venv/bin/python tools/cad/render_model.py src/roboterarm_description docs/img/armmodell.png
```

```bash
.venv/bin/python tools/cad/massbild.py src/roboterarm_description hardware/cad/arm_2027-01-01_massbild.png
```

```bash
.venv/bin/python -I tools/cad/grenzen_pruefen.py build/arm_mess build/arm_mess/grenzen.json
```

Die Berührwinkel legt es daneben als `grenzen_cad.json` ab. Die Datei gehört nach `src/roboterarm_description/config/`; `test_model.py` hält die Grenzen mindestens 4° davor.

## Wie gemessen wird

- Die Achsen kommen aus den Zylinderflächen der Motoren, nicht aus Hüllkästen. Je Motor zählt die Achse mit der größten Zylinderfläche.
- Der Greifpunkt ist die Mitte zwischen den Innenflächen der beiden Greifpads.
- Die Blickrichtung der Kamera ist die Normale des Frontglases.

## Was bei einer neuen STEP-Datei anzupassen ist

- `link_of` in `measure_step.py` liest das Glied aus der obersten Baugruppe, `Link0_Basis` bis `Link6_J6_Greifer`. Bis zum CAD V1.0 standen dort die Namen der Teile.
- Die Motoren findet `measure_step.py` als `RobStride02…` und `RobStride00…` in dem Glied vor ihrem Gelenk, die Halteplatte als `J1_Motorhalter_Basis`.
- `CAD_POSE_DEG` in `build_model.py` nennt die Stellung, in der die Datei gezeichnet ist. Das ist J5 = −90°, auch im CAD vom 01.01.2027.
- `COLLISION` in `build_model.py` nennt, welche Teile in welchem Kollisionskörper liegen.
- Grenzen und Drehrichtungen stehen in `JOINTS` und müssen zu `contracts/gelenke.md` passen.

Teile, die weit neben dem Arm liegen, und doppelte Teile lässt `measure_step.py` weg und nennt sie in der Ausgabe.
