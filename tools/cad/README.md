# Werkzeuge: von der STEP-Datei zum Armmodell

Drei Skripte. Sie lesen nur Dateien und sprechen keine Hardware an.

| Skript | Aufgabe | Braucht |
| --- | --- | --- |
| `measure_step.py` | Liest die STEP-Datei, ordnet jedes Teil einem Glied zu und misst Achsen, Greifpunkt, Fingerspitzen und Kamera. | `cadquery-ocp`, `numpy` |
| `build_model.py` | Schreibt daraus das Modell, die Netze und die Kollisionskörper ins Paket `roboterarm_description`. | `numpy`, `fast-simplification` |
| `render_model.py` | Zeichnet das Modell in vier Stellungen nach `docs/img/armmodell.png`. | `numpy`, `matplotlib`, `xacro` |
| `grenzen_pruefen.py` | Dreht jedes Gelenk, bis sich seine beiden Glieder berühren, in voller Auflösung der STEP-Datei, und vergleicht mit den Grenzen (A3). Etwa 8 Minuten. | `numpy`, `scipy` |

## Ablauf

```bash
python3 -m venv .venv
```

```bash
.venv/bin/pip install cadquery-ocp numpy fast-simplification matplotlib xacro pytest
```

```bash
.venv/bin/python tools/cad/measure_step.py hardware/cad/arm_v1.0.step build/arm_mess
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
.venv/bin/python -I tools/cad/grenzen_pruefen.py build/arm_mess build/arm_mess/grenzen.json
```

Die Berührwinkel daraus stehen in `src/roboterarm_description/config/grenzen_cad.json`; `test_model.py` hält die Grenzen mindestens 4° davor.

## Wie gemessen wird

- Die Achsen kommen aus den Zylinderflächen der Motoren, nicht aus Hüllkästen. Je Motor zählt die Achse mit der größten Zylinderfläche.
- Der Greifpunkt ist die Mitte zwischen den Innenflächen der beiden Greifpads.
- Die Blickrichtung der Kamera ist die Normale des Frontglases.

## Was bei einer neuen STEP-Datei anzupassen ist

- `link_of` in `measure_step.py` ordnet die Teile über ihre Namen den Gliedern zu. Neue oder umbenannte Teile dort eintragen.
- `CAD_POSE_DEG` in `build_model.py` nennt die Stellung, in der die Datei gezeichnet ist. Für V1.0 ist das J5 = −90°.
- `COLLISION` in `build_model.py` nennt, welche Teile in welchem Kollisionskörper liegen.
- Grenzen und Drehrichtungen stehen in `JOINTS` und müssen zu `contracts/gelenke.md` passen.

Teile, die weit neben dem Arm liegen, und doppelte Teile lässt `measure_step.py` weg und nennt sie in der Ausgabe.
