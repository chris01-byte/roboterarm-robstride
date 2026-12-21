# MuJoCo: Bericht

Bericht zum Auftrag in [`mujoco_konzept.md`](mujoco_konzept.md). Nach jeder Stufe kommt ein Abschnitt dazu.

## M0: Einrichten und Rauchtest

Stand: 21.12.2026, Zweig `mujoco/m1-arm` von `main` mit Commit 910b7e4.

### Ergebnis

- Der Rauchtest aus Anhang A zeigt in allen fünf Stellungen `Abw. max 0.0000 Nm`.
- Der Echtzeitfaktor dieses Rechners liegt bei 227 bis 230, für den Arm allein ohne Kontakt. Der Rechner aus dem Konzept kam auf 66.
- Alle Pakete bauen. Alle Prüfungen bestehen, keine wird übersprungen.

Damit ist M0 nach Abschnitt 6 fertig. Die Umgebung weicht vom Konzept ab, siehe unten.

### Rechner

| | Konzept | Dieser Rechner |
| --- | --- | --- |
| System | Ubuntu 24.04 | Ubuntu 26.04, 32 Kerne |
| Python | 3.12 | im System 3.14.4, in der Umgebung 3.12.16 |
| ROS 2 | Jazzy aus apt | im System keins, in der Umgebung Jazzy aus RoboStack |
| numpy | 1.26.x | 1.26.4 |
| MuJoCo | 4.2.0 | 4.2.0 |

### Sicherheit

- Keine CAN-Schnittstelle: `ip -brief link show type can` ist leer.
- `/dev/ttyUSB0` steckt: ein Seriell-Adapter mit CH340 (`1a86:7523`). Der U2D2 des Greifers ist es nicht, der hat einen FTDI-Baustein. Der Person gemeldet. Der angemeldete Benutzer ist nicht in der Gruppe `dialout`, Programme ohne Sonderrechte können das Gerät nicht öffnen.
- Bis das geklärt ist, läuft keine ROS-Startdatei und keine Ablaufprüfung. Einrichten, Bauen, die Prüfungen ohne ROS und der Rauchtest sprechen keine Hardware an.
- Das Labornetzteil lässt sich von hier nicht prüfen. Die Person bestätigt es.
- `ROS_DOMAIN_ID=77` und `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` setzt die Umgebung selbst. Auf dem Rechner läuft zugleich ein anderes ROS-System mit ROS 2 Humble. Die eigene Domäne ist hier also wirklich nötig.

### Abweichung: pixi statt apt und venv

Auf Ubuntu 26.04 gibt es ROS 2 Jazzy nicht aus apt. Die Person hat am 21.12.2026 entschieden: ROS 2 Jazzy aus RoboStack mit pixi, so wie schon andere ROS-Arbeit auf diesem Rechner läuft. Python 3.12 und numpy 1.26 bleiben wie im Konzept, und es braucht kein sudo.

Alles liegt außerhalb des Repos in `~/venvs/mujoco`. Die Umgebung braucht 3,9 GB, dazu kommt der gemeinsame Paket-Cache von pixi.

| Datei | Inhalt |
| --- | --- |
| `pixi.toml` | die Umgebung: Kanäle `robostack-jazzy` und `conda-forge`, von PyPI `mujoco==4.2.0` und `python-fcl` |
| `aktivieren.sh` | aktiviert die Umgebung, dann Treiber und Workspace: `source ~/venvs/mujoco/aktivieren.sh` |
| `treiber_ws/` | `robstride_ros2` 0.3.0 aus der Quelle, Commit 037be9f, MIT. Nur `robstride_driver` und `robstride_ros2_control`, die Beispiele nicht. RoboStack hat den Treiber nicht. |
| `rauchtest.py` | das Skript aus Anhang A, unverändert |

Gebaut wird aus der aktivierten Umgebung mit `colcon build --symlink-install`. Die erste Zeile der Programme zeigt auf `~/venvs/mujoco/.pixi/envs/default/bin/python3.12`. Das ist die Prüfung aus M0 für diese Umgebung.

Gefunden beim Einrichten:

1. **setuptools bleibt bei 68**, wie in Ubuntu 24.04 (68.1.2). Ab 72 fehlt `tests_require`. Daran erkennt colcon pytest. Sonst startet `colcon test` unittest und meldet „NO TESTS RAN“ mit Code 5. Ab 80 fehlt `develop --editable`, dann bricht `--symlink-install` ab.
2. **MuJoCo ab 4.0** ist ein Metapaket. Der kompilierte Teil heißt `mujoco-core`, dazu kommt `mujoco-studio`. `pip install "mujoco==4.2.0"` aus dem Konzept bleibt richtig.
3. **python-fcl** gibt es nur auf PyPI. Ohne es überspringt `test_config.py` die Prüfung `test_srdf_is_up_to_date`.

Versionen, die vom Ablauf am 19.12.2026 abweichen: OpenCV 5.1.0, `dynamixel_sdk` 4.0.3 statt 4.1.0. MoveIt ist 2.12.4. Ob das die Ablaufprüfungen ändert, zeigt der erste Lauf mit der Attrappe.

Nicht in der Umgebung sind `rviz2` und `joint_state_publisher_gui`. Sie werden nur mit `rviz:=true` und für `view.launch.py` gebraucht und lassen sich mit `pixi add` nachholen.

### Ausgangsstand vor jeder Änderung

| Prüfung | Ergebnis |
| --- | --- |
| `colcon build --symlink-install` | 10 Pakete gebaut |
| `colcon test`, `colcon test-result --verbose` | 243 Prüfungen, 0 Fehler, 0 Fehlschläge, 0 übersprungen |
| `pytest` im Hauptordner | 241 bestanden |

### Rauchtest

Drei Läufe. Ausgabe des ersten, gekürzt:

```text
geladen in 0.03 s: 11 Körper, 6 Gelenke, 26 Geometrien, 7 Netze, 74998 Dreiecke
null             ... Abw. max 0.0000 Nm  Eigenkontakte [('arm_base_link', 'arm_link1')]
bereit_aehnlich  Haltemoment MuJoCo [ 0.     5.023 -1.08   1.069  0.017  0.193] ... Abw. max 0.0000 Nm
zufall0          ... Abw. max 0.0000 Nm
zufall1          ... Abw. max 0.0000 Nm
zufall2          ... Abw. max 0.0000 Nm
Fall 3 s, Endlage Grad  MuJoCo   [-58.9  -3.3  64.4   3.7  91.4  -7.6]  max rad/s [4.3  3.64 4.89 8.45 1.09 2.26]
Fall 3 s, Endlage Grad  Attrappe [-60.   -5.  153.1  -8.4  96.3  11.3]  max rad/s [0.   3.02 8.06 4.44 0.99 4.1 ]
3000 Schritte à 1 ms in 0.013 s Rechenzeit, Echtzeitfaktor 229
```

- Laden: 0,02 bis 0,03 s.
- Eigenkontakt in jeder Stellung nur `arm_base_link` mit `arm_link1`, wie in Fallstrick 3.
- Der Fall gleicht der Tabelle in Fallstrick 6 auf jede gezeigte Stelle.
- Echtzeitfaktor in drei Läufen 227, 229 und 230. Das gilt für den Arm allein ohne Kontakt. Für die ganze Szene misst T15 neu.

### Offene Punkte

- `/dev/ttyUSB0` abziehen oder benennen, Labornetzteil bestätigen. Erst dann laufen Startdateien und Ablaufprüfungen, also T5 in M1. *Erledigt: Die Person hat den Adapter am 21.12.2026 um 18:56 abgezogen und das Netzteil bestätigt.*
- Die Ablaufprüfungen mit der Attrappe sind in dieser Umgebung noch nicht gelaufen. Sie laufen vor der ersten Änderung als Ausgangsstand für T5 und T16. *Erledigt in M1: alle bestanden, Messwerte wie am 19.12.2026.*
- `CURRENT_STATE.md` nennt diese Umgebung noch nicht. Das kommt mit M1. *Erledigt mit M1.*

### Frage an die Person

M0 bringt nur diesen Bericht. Vorschlag: Er geht zusammen mit M1 nach `main`. Soll er früher allein gehen?

## M1: Arm in MuJoCo hinter der CAN-Attrappe

Stand: 21.12.2026. T1 bis T5 bestehen, und ohne `physik` ist alles wie vorher grün. Damit ist M1 nach Abschnitt 6 fertig. Zwei Abweichungen vom Konzept warten noch auf die Zustimmung der Person (1 und 3 unten).

### Was gemacht ist

| Commit | Inhalt |
| --- | --- |
| 49dff1d | Paket `roboterarm_mujoco`: `modell.py` baut das Modell zur Laufzeit über MjSpec, `arm.py` mit `MujocoArm(FakeArm)`, `traegheit.py`, `config/mujoco.yaml`, Prüfungen T1 bis T4. Einzelheiten in der README des Pakets. |
| bcf7981 | Haken in `fake_bus_node.py`, Programm `attrappe_mujoco`, Startargument `physik` in `sim.launch.py` und den `*_sim.launch.py` |

- **Der Haken:** `ARM = FakeArm` als Klassenattribut, und `main()` nimmt die Knotenklasse. Sonst ändert sich an diesem Knoten nichts.
- **`physik`:**
  - `physik:=attrappe` ist die Vorgabe und startet `roboterarm_sim/attrappe`.
  - `physik:=mujoco` startet `roboterarm_mujoco/attrappe_mujoco`: derselbe Knoten `roboterarm_attrappe` mit denselben Themen und Diensten.
  - Ohne MuJoCo bricht er mit Meldung ab und fällt nie still auf die Attrappe zurück.

### Prüfungen

| Nr. | Prüfung | Grenze | Ergebnis |
| --- | --- | --- | --- |
| T1 | Lagen der Glieder gegen `Chain.frames`, 20 zufällige Stellungen | 1e-6 m | 2e-16 m, Drehung 6e-16. Bestanden. |
| T2 | Haltemomente gegen `gravity_and_inertia()`, 20 Stellungen | 1e-3 Nm | ohne Nutzlast 2e-15 Nm, mit 0,85 kg 4e-15 Nm. Bestanden. |
| T3 | `test_sim.py` mit beiden Physiken | alle bestanden, Abweichungen begründet | 21 von 23 Prüfungen mit Arm laufen unverändert auch mit MuJoCo. Die Überlast-Prüfung (2 Fälle) ist ersetzt, siehe Abweichung 2. Bestanden. |
| T4 | Halten in Bereit, 10 s mit Freigabe | 0,5°, kein Schwingen | Effektivwert der Drehzahl 7,5e-3 rad/s. Nach 1 s wandert nichts mehr über 0,05°. Die Grenze gilt gegen die Attrappe statt gegen Bereit, siehe Abweichung 1. |
| T4 | Fall ohne Strom | nach 5 s in Ruhe, innerhalb der Anschläge | aus Bereit in Ruhe ab 3,1 s, aus der Stellung des Rauchtests ab 1,4 s, beide innerhalb. Bestanden. |
| T5 | `ablauf_sim.py` mit `physik:=mujoco` | alle Schritte | 13 von 13 Schritten, „alles in Ordnung“. Bestanden. |
| ohne `physik` | alle Ablaufprüfungen wie vorher | bestanden | `sim`, `lesen`, `planung`, `nachmessen`, `kalibrierung` und `greifen` bestanden, Messwerte wie am 19.12.2026 |

`colcon test-result`: 311 Prüfungen, 0 Fehler, 0 Fehlschläge, 0 übersprungen. `pytest` im Hauptordner: 309 bestanden.

### T5: Messwerte aus `ablauf_sim.py`

| Messwert | 19.12.2026 | Attrappe | MuJoCo |
| --- | --- | --- | --- |
| Größte Abweichung in Bereit | 0,6° | 0,58° | 0,58° |
| Größte Geschwindigkeit bei 8 s Fahrzeit | 0,37 rad/s | 0,37 rad/s | 0,33 rad/s |
| Haltemoment in Bereit, J2 und J4 | 4,8 und 1,5 Nm | 4,8 und 1,5 Nm | 4,7 und 1,5 Nm |
| Größte Abweichung mit 0,85 kg | 1,7° | 1,71° | 1,79° |
| Haltemoment mit 0,85 kg, J2, J4, J6 | 7,4 / 4,1 / 1,8 Nm | 7,4 / 4,1 / 1,8 Nm | 8,0 / 4,2 / 1,9 Nm |
| Alter der Sollwerte bei der Attrappe: Median, 99 %, höchstens | 1,8 / 12,5 / 27 ms | 1,2 / 8,8 / 25 ms | 2,0 / 6,0 / 9,9 ms |
| Gesperrte Freigabebefehle: am Wächter vorbei, Busaussetzer, Stromausfall | 18, 6, 6 | 18, 6, 6 | 18, 6, 6 |
| Hängestellung nach dem Busaussetzer, J2 / J4 / J6 | | −0,5° / −1,2° / 5,2° | 1,6° / −3,9° / −7,5° |
| 3 kg in Bereit: J4 danach | | 5,4° | −21,1° |

- Die Schwerkraft fordert mit 0,85 kg an J2 genau 8,0 Nm (T2). Die Attrappe zeigt 7,4 Nm, weil ihre Haftreibung an J2 bis 0,8 Nm mitträgt. Beide Werte liegen in diesem Band.
- Die Hängestellung nach dem Busaussetzer gleicht dem Fall aus Bereit in T4.
- Mit 3 kg schwingt J4 in beiden Physiken um die Lage, in der die Momentgrenze reicht. Die Ablaufprüfung trifft ihn in anderer Phase. Sie prüft nur das Nachgeben und besteht mit beiden.
- Die Sollwerte kommen mit MuJoCo schneller an: Die Physik braucht weniger Rechenzeit im Knoten.

### Ablaufprüfungen ohne `physik`

| Prüfung | Dauer | Ergebnis |
| --- | --- | --- |
| `ablauf_sim.py` | 106 s | 13 Schritte, Messwerte oben |
| `ablauf_lesen.py` | 13 s | Anzeige gleich der Attrappe, größte Abweichung 0,00°, nur Lesefragen. Startreihenfolge siehe Befunde. |
| `ablauf_planung.py` | 228 s | 22 von 30 Stellen greifbar, gemittelt höchstens 0,41 rad/s, Spitze 0,47 rad/s |
| `ablauf_nachmessen.py` | 372 s | 8 von 8 Plätzen, Lage im Mittel 0,42 mm, höchstens 0,83 mm daneben |
| `ablauf_kalibrierung.py` | 267 s | 24 von 24 Lagen, Restfehler 0,169 px, Kamerasitz auf 0,08 mm und 0,037° |
| `ablauf_greifen.py` | 941 s | alles in Ordnung: 63,5 mm bei 65 mm Dose, 20,0 N je Finger, Dose 0,7 mm zur Mitte |

Höchste Drehzahl je Gelenk beim Fall ohne Strom (T4), in rad/s:

| Start | Physik | J1 | J2 | J3 | J4 | J5 | J6 | in Ruhe ab |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Bereit | MuJoCo | 0 | 2,97 | 0 | 10,91 | 0 | 2,47 | 3,1 s |
| Bereit | Attrappe | 0 | 2,15 | 0 | 9,27 | 0 | 11,41 | 1,9 s |
| Rauchtest | MuJoCo | 5,87 | 3,55 | 4,93 | 8,07 | 1,05 | 2,81 | 1,4 s |
| Rauchtest | Attrappe | 0 | 3,01 | 8,07 | 4,38 | 0,95 | 4,03 | 0,7 s |

Jeweils 1 s mit Freigabe gehalten, dann Strom aus. Gerechnet mit den Trägheitstensoren aus `mujoco.yaml`, anders als im Rauchtest.

### Abweichungen vom Konzept

1. **T4 Halten: Grenze gegen die Attrappe statt gegen Bereit.**
   - Gegen Bereit schafft die Grenze 0,5° auch die Attrappe nicht. J4 hängt eingeschwungen 0,58° durch, mit MuJoCo 0,57°, weil der Regler die Schwerkraft nicht ausgleicht: 1,39 Nm bei kp 150. Das steht als offener Punkt für A5 in `CURRENT_STATE.md`.
   - Geprüft wird deshalb: MuJoCo hält dort, wo die Attrappe hält, auf 0,5°. Gemessen sind höchstens 0,075° (J6).
   - Dazu: kein Wandern nach 1 s und der Effektivwert der Drehzahl unter 0,01 rad/s.
   - Zustimmung der Person offen.
2. **T3: eine Prüfung der Attrappe durch eine Prüfung der Eigenschaft ersetzt.**
   - Betroffen ist `test_an_overload_makes_the_arm_give_way_instead_of_straining_the_motors`. Mit 3 kg in Bereit und Momentgrenzen gibt J4 nach und schwingt dann um etwa 34°: Dort reichen 6 Nm gegen die Schwerkraft, und `kd` wirkt nicht, solange das Moment an der Grenze klebt.
   - Die Prüfung liest J4 nach genau 3 s ab. Die Attrappe steht dann bei 15,8° und besteht. MuJoCo schwingt mit anderer Dauer und steht bei 63,8°, nachgegeben hatte J4 vorher bis −9,6°.
   - Ersatz: `test_t3_ueberlast_gibt_mit_momentgrenzen_nach` prüft, dass J4 im Lauf über 45° nachgibt und kein Motor über seine Grenze geht. Den Fall ab Werk übernimmt er unverändert.
3. **Nutzlast am Greifpunkt aus dem URDF.**
   - Die Attrappe nimmt ohne `grasp_point` in `sim.yaml` den Punkt `[0, 0, −0,187]`. Das URDF hat `[0,000582, −0,000004, −0,187244]`, also 0,6 mm daneben.
   - Bei 0,85 kg in Bereit macht das bis 0,004 Nm aus. MuJoCo nimmt die Geometrie aus dem URDF, T2 vergleicht beide mit diesem Punkt.
   - Vorschlag: `grasp_point` aus dem URDF als neuen Schlüssel in `sim.yaml`. Dann rechnen beide Physiken gleich. Das ändert die Attrappe minimal und braucht die Zustimmung der Person.
4. **Anschläge und Haftreibung hart eingestellt** (`mujoco.yaml`, Annahme). Mit den Vorgaben von MuJoCo kroch J6 in der Hängestellung 2,0° in 10 s, weil Haftreibung in MuJoCo eine weiche Nebenbedingung ist. J4 ging bei 6 Nm 0,39° über den Anschlag. Jetzt sind es 0,003° und 0,0001°.

### Befunde

- **Gekoppelter Fall.** Aus der Stellung des Rauchtests dreht J1 mit bis zu 5,9 rad/s und endet bei −70,7° statt −60°. In der Attrappe bleibt J1 stehen.
- **Eigenkontakte.** In 20 000 zufälligen Stellungen innerhalb der Grenzen berührt die Hand (`arm_link6`) den Fuß, `arm_link1`, `arm_link2` oder `arm_link3`, bis 58 mm tief. Das sind echte Selbstkollisionen. MuJoCo rechnet sie, die Bahnplanung meidet sie.
  - Fuß und `arm_link2` berühren sich ab J2 104,6°, Quader gegen Quader. Innerhalb der Grenze sind es bis 0,4 mm, am Anschlag bis 5,4 mm. MoveIt prüft dieses Paar ebenfalls, das SRDF schließt es nicht aus. Deshalb kein Ausschluss.
  - Ausgeschlossen ist nur Fuß gegen `arm_link1`. Die beiden berühren sich in jeder Stellung, eine Prüfung belegt das.
  - In den festen Haltungen (Ruhe, Kamera vorn, Tragen, Bereit, Tragen am Tisch) berührt sich der Arm nicht.
- **`ablauf_lesen.py` braucht die dokumentierte Startreihenfolge.**
  - Es wartet als einziges Skript nicht auf die Simulation und vergleicht ab dem eigenen Start 12 s lang.
  - Gleichzeitig mit der Startdatei gestartet, sieht es den Arm fallen. Die Anzeige des Lesewerkzeugs ist bis zu 33 ms alt (30 Abfragen je Sekunde), im Fall sind das bis 26°.
  - So gestartet scheiterte es in 7 von 8 Läufen mit 19° bis 26°, mit und ohne den Haken gleich. Mit 10 s Abstand, wie im Kopf des Skripts beschrieben, lag die Abweichung bei 0,00°.
  - Vorschlag: Das Skript wartet, bis der Arm steht, bevor es vergleicht.
- **MuJoCo 4 im Einzelnen.**
  - Die Gelenkdämpfung ist ein Polynom `[a, b, c]`. Nur `a` ist belegt.
  - Ein mit MjSpec angelegter Körper ohne gesetztes `ipos` bekam seinen Schwerpunkt um die eigene Lage versetzt. Die Nutzlast saß dadurch beim doppelten Abstand, T2 wich um 1,5 Nm ab. Jetzt steht `ipos = 0` ausdrücklich.
- **Rechenzeit.** `MujocoArm` mit den sechs Motoren in Python rechnet 52-mal so schnell wie die Echtzeit, die Attrappe 10-mal. Im Knoten kommen die Sollwerte mit MuJoCo sogar schneller an (T5).

### Offene Punkte

- Zustimmung zu Abweichung 1 (T4) und zum Vorschlag in Abweichung 3 (`grasp_point`).
- Die Trägheitstensoren sind Annahmen. Die Person hat angeboten, die Massen der Glieder zu liefern. Masse und Schwerpunkt gehen nach `sim.yaml`, das braucht ihre Zustimmung. Trägheitstensoren gehen nach `mujoco.yaml`.
- `ablauf_lesen.py`: auf Ruhe warten, siehe Befunde.
- Nächste Stufe: M2, Greifer, Tisch und Gegenstände.

### Frage an die Person

Darf `mujoco/m1-arm` nach `main`, als Vorspulen ohne Zusammenführungscommit?
