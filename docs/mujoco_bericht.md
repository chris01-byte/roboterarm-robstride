# MuJoCo: Bericht

Bericht zum Auftrag in [`mujoco_konzept.md`](mujoco_konzept.md). Nach jeder Stufe kommt ein Abschnitt dazu, danach die Griffserie C6 aus dem Masterplan und die Werte des Besitzers vom 01.01.2027: Massen aus dem CAD und Silikonbacken. Zuletzt das Armmodell aus diesem CAD.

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

Stand: 21.12.2026. T1 bis T5 bestehen, und ohne `physik` ist alles wie vorher grün. Damit ist M1 nach Abschnitt 6 fertig. Der Abweichung 1 unten hat die Person am 22.12.2026 zugestimmt, der Vorschlag in Abweichung 3 ist noch offen. Nach dem Rebase auf `main` mit dem Gleichtakt gilt das auf diesem Rechner nach der Wanduhr (`gleichtakt:=false`). Im Gleichtakt scheitert hier schon die Freigabe, auch ohne MuJoCo, siehe unten.

### Was gemacht ist

| Commit | Inhalt |
| --- | --- |
| bfb0a27 | Bericht M0 |
| 2115af6 | Paket `roboterarm_mujoco`: `modell.py` baut das Modell zur Laufzeit über MjSpec, `arm.py` mit `MujocoArm(FakeArm)`, `traegheit.py`, `config/mujoco.yaml`, Prüfungen T1 bis T4. Einzelheiten in der README des Pakets. |
| 154c823 | Haken in `fake_bus_node.py`, Programm `attrappe_mujoco`, Startargument `physik` in `sim.launch.py` und den `*_sim.launch.py` |
| 60652d0 | Bericht M1, `CURRENT_STATE.md`, Masterplan |
| f07eb6d | Ansicht mit `ansicht:=true` |

Die Commits liegen nach einem Rebase auf `main` (`d6c5b60`, Gleichtakt). Vor dem Rebase hießen sie 3af7e4c, 49dff1d, bcf7981 und 2d6ed76. Der alte Stand liegt lokal als Zweig `backup/mujoco-m1-vor-rebase`.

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

### Rebase auf `main`: A9 und Gleichtakt

Während M1 lief, kamen drei Commits nach `main`: das Körpermodell aus A9 (b305c97, 888c735) und der Gleichtakt (d6c5b60). Der Zweig ist darauf neu aufgesetzt.

- **Überschneidungen:** `fake_bus_node.py`, die fünf Startdateien, `CURRENT_STATE.md` und der Masterplan.
  - In `fake_bus_node.py` steht jetzt beides, der Gleichtakt und der Haken.
  - Die Startdateien reichen `gleichtakt` und `physik` durch. Auch `attrappe_mujoco` bekommt `gleichtakt` und `use_sim_time: False`.
  - Im Gleichtakt ruft dessen Schleife `MujocoArm.step(dt)` auf wie bei der Attrappe. Eine eigene Uhr braucht `MujocoArm` nicht.
- **Im Gleichtakt scheitert auf diesem Rechner die Freigabe, mit beiden Physiken gleich.**
  - Beim Aktivieren meldet der Treiber „Motor enable confirmation attempt 1/3“ bis „3/3 failed“ und dann „Not all motors entered Run mode“.
  - Danach scheitert alles, was einen laufenden Regler braucht: `ablauf_sim` mit 19 Fehlschlägen, dazu `planung`, `nachmessen`, `kalibrierung` und `greifen`.
  - Auf dem reinen `main` (`d6c5b60`) ohne die Commits dieses Zweigs zeigt sich derselbe Fehler. Er liegt also nicht an MuJoCo.
  - Vermutung, nicht geprüft: Ein Teil des Treibers bewertet die Rahmen nach der Wanduhr, die Attrappe stempelt sie im Gleichtakt mit Simulationszeit. Der Gleichtakt gehört nicht zu diesem Auftrag.
- **Nach der Wanduhr (`gleichtakt:=false`) bestehen alle Ablaufprüfungen** auf dem neu aufgesetzten Zweig:

| Prüfung | Physik | Dauer | Ergebnis |
| --- | --- | --- | --- |
| `ablauf_sim.py` | Attrappe | 108 s | alles in Ordnung |
| `ablauf_sim.py` (T5) | MuJoCo | 108 s | alles in Ordnung |
| `ablauf_lesen.py` | Attrappe | 13 s | alles in Ordnung |
| `ablauf_planung.py` | Attrappe | 223 s | alles in Ordnung |
| `ablauf_nachmessen.py` | Attrappe | 380 s | alles in Ordnung |
| `ablauf_kalibrierung.py` | Attrappe | 264 s | alles in Ordnung |
| `ablauf_greifen.py` | Attrappe | 916 s | 10 von 10 Griffen, beide Fehlerfälle erkannt |

`colcon test-result`: 341 Prüfungen, 0 Fehler, 0 Fehlschläge, 0 übersprungen. Darin sind die neuen Prüfungen aus A9 und Gleichtakt.

### Ansicht

`ros2 launch roboterarm_bringup sim.launch.py physik:=mujoco ansicht:=true` öffnet den passiven Viewer von MuJoCo (f07eb6d). Das Konzept sieht ihn für M3 vor. Er ist vorgezogen, weil die Person den Arm sehen wollte.

- **Eigener Faden:** Das Fenster hat eine eigene Kopie des Zustands und frischt in einem eigenen Faden 30-mal je Sekunde auf. Die Physik wartet nie auf das Zeichnen.
  - In der ersten Fassung lief `sync()` im Executor der Physik. Mit langsamem Zeichnen scheiterten dann zwei Schritte von `ablauf_sim.py`: eine Spitze von 5,1 rad/s und in Schritt 11 keine Fahrt nach Bereit.
- **Grafikkarte nötig:** Am 21.12.2026 wurde der NVIDIA-Treiber um 17:43 aktualisiert, der Rechner lief aber noch mit dem alten Kernelmodul.
  - Dann zeichnet Mesa in Software (llvmpipe). Das kostete 1364 % CPU, der Bildschirm war nicht mehr bedienbar, und der Lauf wurde abgebrochen.
  - Seitdem nimmt die Ansicht ohne Grafikkarte höchstens vier Fäden.
  - Nach dem Neustart zeichnet die RTX 3090, und der Knoten braucht 30 bis 40 % CPU.
- **Ergebnis mit Fenster:** Mit offenem Fenster auf der Grafikkarte bestand `ablauf_sim.py` alle 13 Schritte mit denselben Werten: 0,36 rad/s, 1,79° mit Last, Sollwerte im Median 2,7 ms alt. Trotzdem gilt: nie in Prüfungen.

### Abweichungen vom Konzept

1. **T4 Halten: Grenze gegen die Attrappe statt gegen Bereit.**
   - Gegen Bereit schafft die Grenze 0,5° auch die Attrappe nicht. J4 hängt eingeschwungen 0,58° durch, mit MuJoCo 0,57°, weil der Regler die Schwerkraft nicht ausgleicht: 1,39 Nm bei kp 150. Das steht als offener Punkt für A5 in `CURRENT_STATE.md`.
   - Geprüft wird deshalb: MuJoCo hält dort, wo die Attrappe hält, auf 0,5°. Gemessen sind höchstens 0,075° (J6).
   - Dazu: kein Wandern nach 1 s und der Effektivwert der Drehzahl unter 0,01 rad/s.
   - Die Person hat am 22.12.2026 zugestimmt.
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
- **Absturz beim Beenden.** `attrappe_mujoco` endet nach SIGINT mit Code −6, mit offenem Fenster mit −11.
  - Nachgestellt ohne Startdatei: zwei Executoren, einer davon im Daemon-Faden wie in `FakeBusNode.main()`. Auch ohne MuJoCo bricht das beim Beenden mit „terminate called without an active exception“ ab.
  - Mit MuJoCo im Prozess trifft es jedes Mal, bei der Attrappe nur manchmal. Die Prüfungen sind dann schon fertig.
  - Die Fäden von `fake_bus_node.py` fasst dieser Auftrag nicht an.
- **`MUJOCO_LOG.TXT`.** MuJoCo schreibt Warnungen in diese Datei im aktuellen Verzeichnis, beim Öffnen des Fensters etwa „OpenGL error 0x502 in or before mjr_makeContext“. Das Fenster läuft trotzdem. Die Datei steht jetzt in `.gitignore`.

### Offene Punkte

- **Gleichtakt auf diesem Rechner:** Die Freigabe scheitert im Gleichtakt, auch auf `main` ohne MuJoCo, siehe oben. Das gehört zum Gleichtakt. Die Person gibt es weiter. *Erledigt am 22.12.2026: Der Wächter läuft jetzt immer nach der Wanduhr (8a4027b). `ablauf_sim.py` besteht hier im Gleichtakt mit Attrappe und MuJoCo, 1,0-fache Echtzeit, längste Lücke 21 und 19 ms bei erlaubten 250 ms.*
- Vorschlag in Abweichung 3 (`grasp_point`). *Der Abweichung 1 (T4) hat die Person am 22.12.2026 zugestimmt.*
- Die Trägheitstensoren sind Annahmen. Die Person hat angeboten, die Massen der Glieder zu liefern. Masse und Schwerpunkt gehen nach `sim.yaml`, das braucht ihre Zustimmung. Trägheitstensoren gehen nach `mujoco.yaml`.
- Absturz beim Beenden, siehe Befunde.
- `ablauf_lesen.py`: auf Ruhe warten, siehe Befunde.
- Nächste Stufe: M2 mit Greifer, Tisch und Gegenständen.

### Frage an die Person

Darf `mujoco/m1-arm` nach `main`, als Vorspulen ohne Zusammenführungscommit? Der Zweig sitzt auf dem heutigen `main` (`d6c5b60`). Er macht `main` im Gleichtakt nicht schlechter: Dort scheitert die Freigabe auf diesem Rechner schon ohne ihn.

## M2: Greifer, Tisch und Gegenstände

Stand: 21.12.2026, Zweig `mujoco/m2-greifer` von `main` mit Commit ce4cc44. T6 bis T11 bestehen. Damit ist M2 nach Abschnitt 6 fertig. Zwei Abweichungen vom Konzept (1 und 2 unten) hat die Person am 21.12.2026 zugestimmt.

### Was gemacht ist

| Commit | Inhalt |
| --- | --- |
| 8bbd95a | Finger, Szene und Gegenstände in `modell.py`, `greifer.py` mit `MujocoGreifer` und `MujocoWelt`, `pruefstand.py`, neue Werte in `mujoco.yaml`, Prüfungen T6 bis T11 |
| 57aa6a4 | Vorführung `ros2 run roboterarm_mujoco vorfuehrung`, Ansicht in eigener Datei, README |

- **Ein Modell:** `MujocoWelt(MujocoArm)` rechnet Arm, Finger, Tisch, Körper des Roboters und Gegenstände zusammen. Boden, Tisch und Körper kommen aus `roboterarm_planning.szene.load()`.
- **Servo und Spindel bleiben in Python.** `MujocoGreifer(Greifer)` ersetzt nur die Quelle der Fingerkraft. `need` ist geerbt und rechnet mit ihr. Der Schritt der Spindel läuft wie in der Attrappe mit 200 Hz, dazwischen fährt das Ziel der Finger gleichmäßig.
- **Der echte Treiber greift damit.** `homemy_gripper` fährt am Pseudo-Terminal zur Referenz, greift ins Leere, greift die Dose und verliert sie. Er meldet jedes Mal das Richtige.
- **Nichts außerhalb des eigenen Pakets ist geändert,** nur `CURRENT_STATE.md`, der Masterplan, `.gitignore` und dieser Bericht.

### Prüfungen

| Nr. | Prüfung | Grenze | Ergebnis |
| --- | --- | --- | --- |
| T6 | Halten mit 20 N je Finger, 10 s | über 30 mm Hub, unter 1 mm und 2° | Dose, Becher und Schachtel: vom Schließen an 0,012 mm und höchstens 0,004°, davon in den 10 s höchstens 0,002 mm. Hub 34 bis 37 mm. Bestanden. |
| T7 | Rutschgrenze | hält 1,5-fach, rutscht 0,5-fach, Grenze ±20 % | Dose 3,22 N statt 3,27 N, siehe unten. Bestanden. |
| T8 | Schieben zur Mitte | kippt nicht | auf 0,03 mm in der Mitte, Neigung höchstens 0,02°. Dose mit 12 statt 15 mm, siehe Abweichung 1. |
| T9 | Leer schließen | Treiber meldet „leer“ | `empty`, Pad an Pad auf 0,03 mm. Bestanden. |
| T10 | Zwei gleiche Läufe | 1e-9 | Unterschied 0. Bestanden. |
| T11 | Strom bei 20 N | 10 % | 335,5 mA, die Regel-Attrappe 335,4 mA. Bestanden. |
| T5 | `ablauf_sim.py` mit `physik:=mujoco`, `gleichtakt:=false` | alle Schritte | noch einmal gelaufen, weil sich `arm.py` und `bus_node.py` geändert haben: „alles in Ordnung“ nach 108 s |

`colcon test-result`: 368 Prüfungen, 0 Fehler, 0 Fehlschläge, 0 übersprungen. `pytest` im Hauptordner: 366 bestanden.

**T7: Rutschgrenze je Finger,** auf 0,2 % eingegrenzt:

| Gegenstand | Regel m·g / (2·µ) | gefunden | 0,5-fach | 1,5-fach |
| --- | --- | --- | --- | --- |
| Dose, 0,40 kg | 3,270 N | 3,219 N (98,4 %) | rutscht 27 mm | hält, 0,02 mm |
| Becher, 0,25 kg | 2,044 N | 2,009 N (98,3 %) | rutscht 28 mm | hält, 0,01 mm |
| Schachtel, 0,20 kg | 1,635 N | 1,668 N (102,0 %) | rutscht 29 mm | hält, 0,01 mm |

Mit 20 N je Finger hat die Dose also gut die sechsfache Sicherheit gegen Rutschen im Stand. Wie viel davon beim Fahren bleibt, zeigt M4.

**T11 mit dem echten Treiber:** Er stellt für 20 N 427 mA ein und schätzt 20,0 N. Wirklich drücken die Finger mit 22,8 N, an der Regel-Attrappe mit 22,6 N. Der Unterschied zu 20 N kommt also aus dem noch nicht kalibrierten Kraftmodell des Treibers, nicht aus MuJoCo.

### Kontakt: was eingestellt ist und warum

Die Haftreibung von MuJoCo gibt etwas nach. Mit den Startwerten aus dem Konzept kroch die Dose im Griff. Gemessen mit 20 N je Finger und 0,40 kg:

| Einstellung | beim Heben | in 10 s Halten |
| --- | --- | --- |
| `impratio` 10 | 0,122 mm, 0,20° | 0,838 mm |
| `impratio` 100 | 0,012 mm, 0,03° | 0,084 mm |
| `impratio` 10, härteres `solimp` (0,99/0,999) | 0,023 mm, 0,05° | 0,164 mm |
| `impratio` 100, härteres `solimp` | 0,006 mm, 0,01° | 0,016 mm |
| `impratio` 10, `solref` 2 ms, härteres `solimp` | 0,012 mm, 0,03° | 0,082 mm |
| `impratio` 10, 5 Durchläufe `noslip`, bisheriges Verfahren | 0,008 mm, 0,00° | 0,016 mm |
| **`impratio` 10, 5 Durchläufe `noslip`, Verfahren „primal“** | **0,007 mm, 0,00°** | **0,000 mm** |

Genommen ist die letzte Zeile. Das Konzept erlaubt `noslip_iterations`, wenn das Schleichen bleibt. Das Verfahren „primal“ ist neu in MuJoCo 4.

- **Zeitschritt:** 1 ms reicht. Mit 0,5 ms liegt die Rutschgrenze der Dose bei 98,6 statt 98,4 % der Regel.
- **Härte:** `solref` 4 ms, das Vierfache des Zeitschritts. *Seit M4 haben die Pads 2 ms, siehe dort.* Drei stehende Gegenstände wandern in 10 s unter 0,2 µm und sinken 2 µm ein.
- **Finger:** Ersatzmasse 0,2 kg. Eigenfrequenz mal Zeitschritt ist 0,36, unter der Grenze 0,5.
- **Rechenzeit:** Arm, Greifer, Tisch und drei Gegenstände laufen beim Greifen mit dem 18-Fachen der Echtzeit. T15 fordert für M3 das Dreifache.

### Abweichungen vom Konzept

1. **T8: Dose 12 mm statt 15 mm neben der Mitte.**
   - 15 mm gehen geometrisch nicht. Die Dose hat 65 mm, ganz offen sind die Backen 91 mm auseinander. Neben der Dose bleiben höchstens 13 mm, bei der üblichen Öffnung von 85 mm nur 10 mm. Bei 15 mm stieße der Finger beim Anfahren auf die Dose.
   - Geprüft sind die Dose mit 12 mm nach beiden Seiten bei 91 mm Öffnung und die Schachtel mit 15 mm bei 85 mm.
   - Die Person hat am 21.12.2026 zugestimmt.
2. **Verlieren: die Pads ohne Reibung und dazu ein leichter Zug nach vorn.**
   - Das Konzept schlägt vor, nur die Reibung für 0,2 s auf null zu setzen. `ablauf_greifen.py` hebt aber nur 30 mm. Die 115 mm hohe Dose rutscht dann auf den Tisch und klemmt dort weiter zwischen den Backen. Der Treiber meldet zu Recht keinen Verlust.
   - Jetzt zieht `lose()` den Gegenstand zusätzlich mit 0,25 m/s aus den Backen, höchstens 0,5 s lang. Danach steht er vor den Fingern, sie schließen weiter, und der Treiber meldet nach 0,3 s selbst „verloren“.
   - Die Person hat am 21.12.2026 zugestimmt.
3. **Hub in T6:** Kommandiert sind 40 mm, damit es wirklich über 30 mm werden. Der Arm gibt unter 0,4 kg etwa 6 mm nach.
4. **Vorführung vorgezogen.** Das Fenster mit Greifer sieht das Konzept für M3 vor. Die Person wollte sehen, was passiert. `vorfuehrung` braucht kein ROS und schreibt mit `--video` auch eine Datei.

### Befunde

- **Der Treiber merkt nicht, wenn ein Gegenstand beim Anheben abrutscht.** Er erkennt einen Verlust nur daran, dass die Finger 3 mm weiter zugehen.
  - Nachgestellt: Dose 30 mm gehoben, dann die Reibung für 0,2 s weggenommen. Sie rutscht auf den Tisch und steht dort zwischen den Backen. Der Treiber meldet auch nach 5 s „gegriffen“.
  - Erst als der Arm auf 120 mm hob und die Pads über die Dose hinausfuhren, gingen die Finger zu, und er meldete „verloren“.
  - Der Treiber am echten Greifer rechnet genauso. Der Ablauf hebt nur 30 mm, dort fiele es also nicht auf.
  - Vorschlag für C6: nach dem Greifen höher heben, als der Gegenstand über die Pads ragt, oder mit der Handkamera nachsehen.
- **Der Kollisionsquader der Hand im URDF füllt den Raum zwischen den Backen.** Für MoveIt ist das vorsichtig und richtig. In MuJoCo stößt er nicht an, an seiner Stelle stehen die Finger.
- **Kippen stimmt mit der Rechnung überein.** Um die untere Kante gestoßen, fällt die Dose ab 5,4 rad/s. In MuJoCo bleibt sie mit dem 0,9-Fachen stehen und fällt mit dem 1,1-Fachen.
- **Das Netz der Hand zeigt den Greifer starr und halb offen.** Für die Ansicht zerlegt `modell.py` es beim Start in Hand, zwei Finger und vier Lenker. Eine Prüfung belegt, dass die sichtbaren Finger auf den Kontaktkörpern liegen.

### Annahmen, die am echten Greifer zu messen sind

- Reibwert der Pads 0,6 und Steifigkeit 30 N/mm je Finger, beide aus `greifer.yaml`.
- Reibwert des Tischs 0,4, Drehreibung 0,005 m, Masse der Finger 26 g, Maße der Pads aus der Konstruktion.
- Die Pads sind glatte Quader ohne ihre Querrillen, die Gegenstände starr und voll. Eine echte Dose gibt nach, und ihr Schwerpunkt liegt vielleicht nicht in der Mitte.

### Offene Punkte

- Aus M1 sind die Zustimmung zu T4 und der Vorschlag zu `grasp_point` noch offen.
- Nächste Stufe: M3 mit dem gemeinsamen Knoten `welt_node`, `physik:=mujoco` in den Startdateien und `ablauf_greifen.py`.

### Frage an die Person

Darf `mujoco/m2-greifer` nach `main`, als Vorspulen ohne Zusammenführungscommit? Antwort vom 21.12.2026: ja.

## M3: Einbindung in Startdateien und Abläufe

Stand: 22.12.2026, Zweig `mujoco/m3-ablaeufe` von `main` mit Commit 62e6405. T12 bis T16 bestehen, alle im Gleichtakt. Damit ist M3 nach Abschnitt 6 fertig. Den beiden Abweichungen vom Konzept hat die Person am 22.12.2026 zugestimmt.

### Was gemacht ist

| Commit | Inhalt |
| --- | --- |
| 7d91dd5 | `welt_node.py`, Programm `welt_mujoco`, Haken in `attrappe_node.py`, Startdateien, Prüfungen |

- **Ein Programm, zwei Knoten.** `welt_mujoco` ersetzt beim Greifen `attrappe` und `greifer_attrappe`. Darin laufen beide Knoten unter ihren bisherigen Namen, mit denselben Themen, Diensten und Parametern. `WeltNode` erbt von der Motor-Attrappe, `GreiferSeite` von der Greifer-Attrappe. Sie teilen sich eine `MujocoWelt` und eine Sperre. Eine Prüfung vergleicht alle Namen mit denen der Attrappen.
- **Haken in `attrappe_node.py`:** Servo, Spindel und Gegenstände baut jetzt die Methode `mechanik()`, und `NUTZLAST_MELDEN` sagt, ob die Masse auf `sim/nutzlast` geht. Sonst ist der Knoten gleich.
- **`sim/nutzlast`:** Der Greifer sendet dort mit MuJoCo nichts, der Gegenstand hängt wirklich an den Fingern. Das Thema wirkt weiter, wenn es jemand anderes sendet. `ablauf_sim.py` tut das.
- **`sim/gegenstaende_lage`** ist neu: `[Art, Name, x, y, z, qx, qy, qz, qw, Zustand]`, die Mitte im Rahmen `arm_base_link`.
- **Welches Programm startet:** Wo die Planung einen Tisch kennt, steht er mit MuJoCo auch in der Physik. Entscheidend ist `greifer_geraet`, das diese Startdateien setzen.

| Startdatei | ohne `physik` | mit `physik:=mujoco` |
| --- | --- | --- |
| `sim`, `kalibrierung_sim` | `attrappe` | `attrappe_mujoco`, nur der Arm |
| `planung_sim`, `nachmessen_sim` | `attrappe` | `welt_mujoco` |
| `greifen_sim` | `attrappe` und `greifer_attrappe` | `welt_mujoco` |

### Prüfungen

| Nr. | Prüfung | Ergebnis |
| --- | --- | --- |
| T12 | `ablauf_sim.py` mit `welt_mujoco`, ohne Tisch, und mit `attrappe_mujoco` | mit beiden „alles in Ordnung“, 104 und 105 s. Bestanden. |
| T13 | `ablauf_greifen.py` mit `physik:=mujoco` | zwei Durchgänge, je 10 von 10 Griffen, beide Fehlerfälle erkannt. Bestanden. |
| T14 | `ablauf_planung.py` und `ablauf_nachmessen.py` mit `physik:=mujoco` | `planung`: 22 von 30 Stellen greifbar wie mit der Attrappe, 243 s. `nachmessen`: 2 von 3 Läufen bestehen, die Lage liegt im Mittel 0,44 mm daneben, mit der Attrappe 0,45 mm. Der dritte Lauf fand an einem von 8 Plätzen keine Bahn, das liegt an der Zufallsplanung und nicht an der Physik, siehe Befunde. Bestanden. |
| T15 | Physik allein mindestens dreimal so schnell wie Echtzeit | 18- bis 21-mal so schnell mit Arm, Greifer, Tisch und drei Gegenständen, also etwa 0,5 ms je Reglertakt statt der erlaubten 3,3 ms. Eine Prüfung hält das fest. Bestanden. |
| T16 | alle Abläufe ohne `physik` | `sim`, `lesen`, `planung`, `nachmessen`, `kalibrierung` und `greifen` bestehen. Eine Prüfung liest dazu aus den Startdateien, dass ohne `physik` genau die beiden Attrappen starten. Bestanden. |

Dauer der Läufe ohne `physik`: `sim` 106 s, `lesen` 13 s, `planung` 250 s, `nachmessen` 381 s, `kalibrierung` 255 s, `greifen` 911 s. Alle liefen nacheinander und ohne Last daneben.

`colcon test-result`: 402 Prüfungen, 0 Fehler, 0 Fehlschläge, 0 übersprungen. `pytest`: 400 bestanden.

### T13: Greifen mit Kontakt neben der Regel-Attrappe

| Messwert | Regel-Attrappe | MuJoCo, 1. Lauf | MuJoCo, 2. Lauf |
| --- | --- | --- | --- |
| Griffe | 10 von 10 | 10 von 10 | 10 von 10 |
| „nichts gegriffen“ und „verloren“ erkannt | ja | ja | ja |
| Lage gemessen, Mittel und höchstens | 0,23 und 0,33 mm | 0,25 und 0,31 mm | 0,24 und 0,34 mm |
| Versatz quer vor dem Schließen | 0,27 und 0,47 mm | 0,24 und 0,35 mm | 0,21 und 0,39 mm |
| Dose beim Schließen verschoben | 0,90 und 1,30 mm | 0,00 und 0,01 mm | 0,01 und 0,01 mm |
| Dose nach dem Absetzen versetzt | 0,82 und 1,14 mm | 0,82 und 0,86 mm | 0,81 und 0,86 mm |
| Dose über dem Tisch nach 30 mm Hub | 24,6 bis 25,2 mm | 24,4 bis 24,6 mm | 24,3 bis 24,5 mm |
| Weite der Backen im Griff | 63,5 mm | 63,3 mm | 63,3 mm |

- **Der Griff hält auch beim Tragen.** Die Dose hängt nur an der Reibung der Pads, fährt nach „Tragen am Tisch“ und zurück und steht danach wieder.
- **Beim Schließen gibt der Arm nach, nicht die Dose.** Bis etwa 1 mm Versatz weicht die Hand aus, und die Dose bleibt stehen. Bei 3 mm rutscht die Dose 0,6 mm und die Hand weicht 2,3 mm, bei 10 mm sind es 6,9 und 2,9 mm. Danach steht die Dose jedes Mal auf 0,03 mm in der Mitte. In der Regel-Attrappe rutscht immer die Dose.

### Gleichtakt und Wanduhr

- **Tempo:** Alle Läufe rechnen mit 0,996- bis 1,000-facher Echtzeit, mit MuJoCo genauso wie mit der Attrappe.
- **Der Greifer-Treiber nach der Wanduhr stört hier nicht.** Ohne ROS mit gebremster Physik geprüft: Mit halber Geschwindigkeit findet er die Referenz, meldet „leer“, greift und merkt den Verlust. Mit 0,35- und 0,25-facher Echtzeit scheitert schon die Referenzfahrt: Er findet den Anschlag nicht rechtzeitig oder hält den langsam drehenden Servo für stehend. Auf einem Rechner, der weniger als etwa die halbe Echtzeit schafft, laufen die Greifabläufe mit MuJoCo also nicht. Die Regel-Attrappe hat diese Grenze nicht, ihr Greifer rechnet nach der Wanduhr.
- **Lücken zwischen zwei Sollwerten:** meist unter 32 ms. In den Greifabläufen gab es je eine größere: 114 ms mit der Attrappe, 118 und 281 ms mit MuJoCo. Zwei davon lagen bei derselben Simulationszeit, 709,5 s, einmal mit und einmal ohne MuJoCo. Der Treiber hält erst nach 500 ms an. *Ursache in M4 gefunden: ein Rundungsfehler der Simulationsuhr, siehe dort. Am Roboter gibt es ihn nicht.*

### Abweichungen vom Konzept

1. **Bei `sim` und `kalibrierung_sim` bleibt es beim Programm aus M1.** Das Konzept lässt `welt_node` mit `physik:=mujoco` starten, ohne die Startdateien zu unterscheiden. In diesen beiden steht kein Tisch vor dem Arm.
2. **T12 ohne Tisch.** `ablauf_sim.py` lässt den Arm ohne Strom fallen und prüft, dass er danach frei hängt. Mit Tisch läge er auf der Platte. Der neue Schalter `tisch:=false` lässt ihn weg, wie es die Prüfszene der Planung schon kann. Körper des Roboters und Finger sind dabei.

### Befunde

- **Absturz beim Beenden, siehe M1.** Er trifft auch die Attrappe ohne MuJoCo, abgeschottet in 2 von 3 Versuchen (Exit −6). `attrappe_mujoco` und `welt_mujoco` beenden sich jetzt selbst, sobald alles aufgeräumt ist, auch wenn Strg+C zweimal kommt, wie von der Startdatei. Übrig bleibt eine Meldung aus dem Busfaden von `fake_bus_node.py`: `bus_executor.spin()` fängt dort `ExternalShutdownException` nicht ab. Die Fäden dieser Datei fasst dieser Auftrag nicht an.
- **Die Zufallsplanung kann einen Ablauf scheitern lassen, mit beiden Physiken.**
  - OMPL sucht eine Bahn, MoveIt prüft sie danach feiner und verwirft sie, wenn ein Zwischenpunkt den Tisch streift. Dann versucht es der Planer neu, höchstens dreimal (`OMPL_ATTEMPTS`).
  - Gezählt über acht Läufe: mit der Attrappe 20 von 105 Versuchen verworfen, mit MuJoCo 13 von 113. Dreimal hintereinander traf es bei beiden je eine Fahrt. Mit der Attrappe war es in der Griffkarte, dort nimmt der Planer einfach die nächste Greiflage.
  - Ein Ablauf mit 25 solchen Fahrten dürfte daran in etwa 5 bis 20 % der Fälle scheitern. Vorschlag: OMPL feiner prüfen lassen (`longest_valid_segment_fraction`) oder mehr Versuche. Die MoveIt-Konfiguration ändert dieser Auftrag nicht.

### Offene Punkte

- Aus M1 sind die Zustimmung zu T4 und der Vorschlag zu `grasp_point` noch offen.
- Nächste Stufe: M4, die kurze Studie zu Greifkraft, Rutschgrenze, Reibwert und Masse, und der Abschluss des Berichts.

### Frage an die Person

Darf `mujoco/m3-ablaeufe` nach `main`, als Vorspulen ohne Zusammenführungscommit? Antwort vom 22.12.2026: ja.

## M4: Auswertung

Stand: 22.12.2026, Zweig `mujoco/m4-auswertung` von `main` mit Commit f2e99b4. Damit ist der Auftrag nach Abschnitt 6 fertig.

### Kurz

Die Zahlen dieser Stufe gelten für Reibwert 0,6. Mit den Silikonbacken sind sie überholt, siehe „Massen aus dem CAD und Silikonbacken“ am Ende.

- **20 N je Finger halten in jedem gerechneten Fall,** im ungünstigsten mit 2,7-facher Reserve, sonst mit 3,5- bis 11-facher.
- **Beim Tragen braucht es rund 1 N mehr als die Regel** `m·g / (2·µ)`, genau 0,6 bis 1,2 N. Beim bloßen Anheben sind es 0,1 bis 0,3 N.
- **Für empfindliche Gegenstände sind 20 N viel.** Der Becher braucht beim Tragen 3 N. Mit 9 N hätte er noch dreifache Reserve.
- **Fällt am Tisch der Strom aus, schlägt die Hand nach 0,12 bis 0,16 s auf,** mit bis zu 1,9 m/s. Was sie trägt, bleibt im Griff.

Alles gilt mit den Annahmen aus `greifer.yaml`, nicht mit Messwerten. `ros2 run roboterarm_mujoco studie` rechnet es neu, sobald gemessene Werte da sind.

### Was gemacht ist

| Commit | Inhalt |
| --- | --- |
| 7019b60 | Kontakt der Pads härter, der Test mit dem echten Treiber in eigenem Prozess |
| f7c9b23 | Programm `studie`, Prüfungen, README |

### Greifkraft

Kleinste Kraft je Finger, bei der der Gegenstand im Griff höchstens 1 mm rutscht. Gefahren wird wie in `ablauf_greifen.py`: 30 mm gerade hoch, 1 s halten, dann „Tragen am Tisch“ und zurück.

| Gegenstand | Regel | anheben | tragen | Reserve bei 20 N |
| --- | --- | --- | --- | --- |
| Dose, 0,40 kg | 3,27 N | 3,48 N | 3,98 N | 5,0-fach |
| Becher, 0,25 kg | 2,04 N | 2,24 N | 3,02 N | 6,6-fach |
| Schachtel, 0,20 kg | 1,64 N | 1,82 N | 2,43 N | 8,2-fach |

- **Warum mehr als die Regel:** Die Regel kennt nur das Gewicht. Beim Fahren kommen kurze Stöße dazu: Die Last an den Pads steigt für Augenblicke auf das 1,2-Fache des Gewichts bei der Dose und auf das 1,4-Fache bei Becher und Schachtel. Um fast denselben Faktor steigt die nötige Kraft. Im Mittel bleibt die Last beim Gewicht.
- **Wie genau das ist:** Ob 0,5 oder 3 mm Rutschen erlaubt sind, ändert die Kraft beim Tragen um höchstens 0,35 N. Ein weicher gerechneter Kontakt (4 statt 2 ms) senkt sie um bis zu 0,5 N.

### Empfindlichkeit

Kraft je Finger beim Tragen und Reserve der 20 N:

| Fall | Dose | Becher | Schachtel |
| --- | --- | --- | --- |
| Vorgabe: Reibwert 0,6, 30 N/mm | 4,0 N, 5,0-fach | 3,0 N, 6,6-fach | 2,4 N, 8,2-fach |
| Reibwert 0,4 | 5,7 N, 3,5-fach | 4,0 N, 5,0-fach | 3,2 N, 6,3-fach |
| Reibwert 0,8 | 3,2 N, 6,3-fach | 2,5 N, 8,1-fach | 2,2 N, 9,3-fach |
| Reibwert 1,0 | 2,7 N, 7,3-fach | 2,2 N, 9,3-fach | 1,9 N, 10,7-fach |
| Masse −30 % | 2,9 N, 7,0-fach | 2,2 N, 9,0-fach | 1,8 N, 10,9-fach |
| Masse +30 % | 5,0 N, 4,0-fach | 3,8 N, 5,3-fach | 3,0 N, 6,7-fach |
| Steifigkeit 15 N/mm | 3,9 N, 5,1-fach | 2,9 N, 6,8-fach | 2,4 N, 8,5-fach |
| Steifigkeit 60 N/mm | 4,0 N, 5,0-fach | 3,0 N, 6,7-fach | 2,3 N, 8,8-fach |
| ungünstig: Reibwert 0,4 und Masse +30 % | 7,3 N, 2,7-fach | 5,1 N, 3,9-fach | 4,0 N, 5,0-fach |
| weiches Silikon: Reibwert 1,0 und 15 N/mm | 2,7 N, 7,5-fach | 2,1 N, 9,6-fach | 1,8 N, 11,1-fach |

- **Der Reibwert zählt am meisten,** dann die Masse. Die Steifigkeit der Finger ändert fast nichts.
- **Silikon:** Am echten Greifer sind Silikonbacken verbaut, `greifer.yaml` rechnet noch mit TPU. Sauberes Silikon greift eher besser als 0,6, dann sind die Werte vorsichtig. Staubiges oder feuchtes kann darunter liegen, dafür steht die Zeile mit 0,4.
- **Nicht gerechnet:** Anstoßen, nasse oder weiche Gegenstände, ein Schwerpunkt neben der Mitte.

### Unterschiede zur Regel-Attrappe

| | Attrappe | MuJoCo |
| --- | --- | --- |
| Fall ohne Strom aus Bereit, frei hängend (M1) | in Ruhe nach 1,9 s | nach 3,1 s, der Arm pendelt aus |
| Kopplung der Gelenke (M1) | J1 bleibt stehen | J1 dreht beim Fall aus der Stellung des Rauchtests mit bis 5,9 rad/s mit |
| Stromausfall in Bereit am Tisch | fällt durch die Platte, der Greifpunkt bis 26 cm darunter | Unterarm und Finger schlagen nach 0,15 s auf, die Finger mit 1,9 m/s |
| Stromausfall beim Tragen am Tisch, leer | fällt durch die Platte, bis 5 cm darunter | Finger nach 0,16 s mit 1,6 m/s auf der Platte. Danach rutscht der Arm vom Tisch, J1 dreht bis an den Anschlag, und nach 1,3 s streift ein Finger mit 0,15 m/s die Glocke des Roboters |
| dasselbe mit der Dose | die Dose geht starr mit | die Dose trifft nach 0,12 s mit 1,2 m/s auf, rutscht 9 mm und bleibt im Griff |
| Schließen, 0,3 mm neben der Mitte (M3) | die Dose rutscht zur Mitte | der Arm gibt nach, die Dose bleibt stehen |
| Rutschgrenze beim Tragen | hält ab der Regel | braucht rund 1 N mehr |
| Verlieren (M2, M3) | der Gegenstand verschwindet | er rutscht heraus und steht vor den Fingern |

Für die Abläufe, die heute geprüft werden, macht das keinen Unterschied: Beide Physiken schaffen 10 von 10 Griffen. Wo es um Kontakt, Fallen und knappe Kräfte geht, taugt die Attrappe nicht.

### Der Kontakt der Pads ist jetzt härter

Bei der Studie fiel auf, dass Gegenstände beim Tragen im Griff wandern, auch mit fünffacher Reserve: 0,6 bis 0,9 mm in 9 s, mit jeder Einstellung der Reibung gleich und nur auf Bögen.

- **Ursache:** MuJoCo gleicht Bewegung im Kontakt mit der Zeitkonstante `solref` aus. Auf einem Bogen hinkt der Gegenstand der Hand deshalb ständig ein wenig nach.
- **Beleg, Dose:** 1,45 mm mit 8 ms, 0,62 mm mit 4 ms, 0,41 mm mit 3 ms, 0,21 mm mit 2 ms.
- **Jetzt:** 2 ms an den Pads, der kleinste Wert, den das Konzept bei 1 ms Zeitschritt erlaubt. Es bleiben 0,2 bis 0,3 mm in 9 s. Bei langem Tragen ist das im Kopf zu behalten.
- **Geprüft:** T6 bis T11 bestehen damit. `ablauf_greifen.py` mit `physik:=mujoco`: wieder 10 von 10 Griffen und beide Fehlerfälle. Nach dem Absetzen steht die Dose jetzt im Mittel 0,46 mm neben ihrem alten Platz, vorher waren es 0,82 mm.

### Die Lücke bei 709,5 s kommt von der Simulationsuhr

In jedem Greifablauf blieb einmal für rund 115 ms der Sollwert aus, immer bei 709,5 s Simulationszeit und mit beiden Physiken.

- **Ursache:** `fake_bus_node.py` zählt die Zeit als Kommazahl in Schritten von 0,01 s hoch. Die Rundungsfehler summieren sich, und nach 709,33 s geht der Zeitstempel auf `/clock` zum ersten Mal 1 ns nach. ros2_control wartet auf den genauen Zeitpunkt und lässt diesen Takt aus. Die Attrappe wartet dann 0,1 s vergeblich auf die Sollwerte und rechnet weiter. Danach ist alles wieder normal.
- **Beleg:** Die Lücke kommt auch, wenn der Arm nur hält. Beginnt die Uhr bei 680 s, kommt sie nach 29,5 s. Zählt die Uhr ganze Schritte, bleibt sie aus, die längste Pause ist dann 21 ms. Speicherbereinigung (höchstens 19 ms) und wachsender Speicher scheiden aus.
- **Bedeutung:** Nur die Simulation ist betroffen und nur Läufe über 11 Minuten 49 Sekunden. Am Roboter läuft die echte Uhr.
- Die 281 ms im ersten Greifablauf passen zum Freigeben der Motoren. Dort gab es im Haltelauf eine Lücke von 343 ms.

### Empfehlungen

| Wert | heute | Vermerk | Empfehlung |
| --- | --- | --- | --- |
| Greifkraft `kraft_n` | 20 N | Vorgabe | behalten. Für empfindliche Gegenstände eine eigene, kleinere Kraft: das Dreifache des Werts beim Tragen, also Dose 12 N, Becher 9 N, Schachtel 7 N |
| Reibwert der Pads | 0,6 | Annahme, für TPU | am Silikon messen, vor allem staubig. Bis dahin lassen |
| Steifigkeit je Finger | 30 N/mm | Annahme | nicht dringend, ändert die nötige Kraft kaum |
| Massen der Gegenstände | 0,40 / 0,25 / 0,20 kg | Annahme | die echten Gegenstände wiegen |
| Reibwert Tisch | 0,4 | Annahme | lassen |
| Massen der Armglieder | `sim.yaml` | nur drei Summen gemessen | die Werte der Person übernehmen, wenn sie da sind |
| Trägheitstensoren | `mujoco.yaml` | Annahme | aus dem CAD, zusammen mit den Massen |

Was am echten Greifer zu messen ist, immer mit einer anwesenden Person:

- **G2:** Drehrichtung und Vorzeichen des Stroms. Dazu den Strom beim freien Fahren, heute mit 0,06 A angenommen.
- **G3:** Weite am Anschlag und Pad an Pad.
- **G4, Küchenwaage:** Kraft je Strom. Der Treiber stellt für 20 N 427 mA ein, in beiden Simulationen drücken die Finger damit 22,6 bis 22,8 N. Dabei auch, wie weit die Spindel zwischen 5 und 20 N fährt: Bei 30 N/mm sind es 0,5 mm je Finger.
- **G5, mit Zugwaage:** Dose mit 5 N greifen und nach unten ziehen, bis sie rutscht. Reibwert = Zugkraft / (2 · Kraft je Finger). Das misst Silikon, Rillen und Gegenstand zusammen. Einmal sauber, einmal staubig.
- **G5:** Ab welcher Kraft verformt sich der Becher? Die Simulation rechnet alles starr.

### Offene Probleme

- **Aus M1:** der Vorschlag zu `grasp_point`. Er soll zusammen mit den gewogenen Massen der Armglieder kommen, dann laufen alle Abläufe nur einmal neu. T4 ist erledigt.
- **Der Greifer-Treiber merkt nicht, wenn ein Gegenstand beim Anheben abrutscht** und zwischen den Backen stehen bleibt (M2).
- **Stromausfall am Tisch:** In 0,12 s kann niemand eingreifen. Bei Versuchen am Tisch gehören Hände und Zerbrechliches nicht unter Arm und Hand.
- **Die Zufallsplanung** lässt gelegentlich einen Ablauf scheitern, mit beiden Physiken (M3).
- **Der Busfaden von `fake_bus_node.py`** meldet beim Beenden eine nicht abgefangene Ausnahme, und die Attrappe endet dabei oft mit Exit −6 (M3).
- **`test_greifer.py` fällt unter Last selten aus:** Treiber und Attrappe teilen sich dort einen Prozess, und dem Treiber fehlt dann eine Antwort innerhalb von 35 ms. Gesehen einmal in etwa zehn vollen Durchgängen. In `test_greifen.py` war es genauso, dort läuft die Welt jetzt in einem eigenen Prozess, seitdem 36 von 36 Läufen bestanden, 24 davon unter Volllast. Vorschlag: dort ebenso.
- **Die Simulationsuhr im Gleichtakt** geht nach 709,33 s um 1 ns nach, siehe oben. Vorschlag: In `fake_bus_node.py` gibt `jetzt_ns()` ganze Schritte zurück, `int(round(self.sim_time / self.dt)) * int(round(self.dt * 1e9))`. Das ist geprüft, aber nicht eingebaut: Den Taktgeber fasst dieser Auftrag nicht an.

### Frage an die Person

Darf `mujoco/m4-auswertung` nach `main`, als Vorspulen ohne Zusammenführungscommit? Antwort vom 22.12.2026: ja.

## C6: Griffserie und Fehlerfälle

Stand: 24.12.2026, Zweig `mujoco/c6-griffserie` von `main` mit Commit 4ac501b, 590 Prüfungen ohne Fehler. Das ist der Meilenstein C6 des Masterplans in der Stufe „gerechnet“, mit der Physik aus diesem Auftrag. Am echten Arm ist nichts davon geprüft.

### Kurz

- **90 von 90 Griffen gelingen,** verlangt sind 81. Dose, Becher und Schachtel stehen an zehn Plätzen, je dreimal, die Schachtel zufällig gedreht.
- **Jeder Fehler endet im Halt,** auch der Not-Halt mitten im Anheben.
- **Der Arm streift den Tisch nicht mehr.** Im ersten Probelauf tat er das auf 2 von 34 freien Fahrten, jetzt auf keiner von über tausend Bahnen. Gemerkt hat das nur die Kontaktphysik.
- **Eine gedrehte Schachtel ist jetzt an allen zehn Plätzen greifbar,** mit waagrechter Hand und zur Not über Eck.

### Was gemacht ist

| Commit | Inhalt |
| --- | --- |
| daf22a1 | MuJoCo meldet, wo der Arm anstößt (`sim/stoesse`) |
| 1aba405 | Schachteln in jeder Drehung greifen |
| b2964bb | Fahrten lassen 10 mm Luft, Greifpunkt 6 cm über dem Tisch |
| 0af5124 | Die Bahnprüfung kennt geneigt gegriffene Gegenstände |
| 09004da | Abgelehnte gerade Bahnen mit halbem Tempo noch einmal planen |
| c183160 | Ablauf `ablauf_serie.py` und seine Auswertung |

### Ergebnis der Serie

`greifen_sim.launch.py physik:=mujoco` und `ablauf_serie.py`, im Gleichtakt, Dauer 2 h 23 min. Ein Griff zählt nur, wenn jeder Schritt besteht und der Arm nirgends anstößt.

Alle 90 gelingen: jeder Gegenstand an jedem Platz dreimal von drei, immer mit waagrechter Hand. In 1016 gefahrenen Bahnen stieß der Arm nirgends an, außer beim Fall nach dem Not-Halt. Von den 30 Schachteln saßen 17 flach zwischen den Backen und 13 schräg oder über Eck. Sieben Griffe brauchten bei einer geraden Bahn den zweiten Versuch mit halbem Tempo.

Davor gab es zwei abgebrochene Anläufe mit denselben Lagen und Drehungen: 14 von 16 und 37 von 39 Griffen. Beide endeten, um gefundene Fehler zu beheben, siehe unten. Weil die Fehler an denselben Lagen gefunden wurden, mit denen die Serie dann bestand, liefen danach noch zehn Schachtelgriffe mit anderem Startwert (`--runden 1 --arten schachtel --zufall 2026`): 10 von 10, ohne Stoß.

Mittel und größter Wert:

| | Dose | Becher | Schachtel |
| --- | --- | --- | --- |
| Lage nach dem Nachmessen daneben | 0,34 mm, 0,69 mm | 0,49 mm, 0,85 mm | 0,31 mm, 0,85 mm |
| Mitte der Hand quer daneben vor dem Schließen | 0,20 mm, 0,55 mm | 0,55 mm, 1,14 mm | 0,56 mm, 1,86 mm |
| nach dem Absetzen neben dem alten Platz | 0,28 mm, 0,46 mm | 0,57 mm, 1,27 mm | 1,91 mm, 12,46 mm |

Vor dem Schließen verschob die Hand nie etwas. Die 12 mm bei der Schachtel entstehen, wenn sie sich beim Schließen gerade dreht: Dabei wandert ihre Mitte. Das betraf 3 von 30.

Nach allen Änderungen bestehen auch die übrigen betroffenen Abläufe: `ablauf_greifen.py` und `ablauf_nachmessen.py` mit beiden Physiken (je 10 von 10 Griffen mit beiden Fehlerfällen, je 8 von 8 Plätzen), `ablauf_planung.py` (22 von 30 Stellen greifbar, wie vorher), `ablauf_kalibrierung.py` und `ablauf_sim.py` mit Arm und Greifer in einer Welt.

### Fehlerfälle

| Fall | Was geschah |
| --- | --- |
| Es steht nichts an der gemeldeten Stelle | „kein Gegenstand an der Stelle“ nach der ersten Messung, zurück nach Ruhe |
| Die Dose steht 45 cm hinter der Kante | gemessen, aber „keine Lösung für den Griff“, zurück nach Ruhe |
| Becher und Schachtel rutschen nach dem Anheben heraus | Verlust erkannt, Halt, gerade zurück, Ruhe |
| Not-Halt mitten im Anheben: der Motorstrom fällt aus | die Fahrt bricht ab, alle Motoren sind aus und bleiben es, der Unterarm fällt auf die Tischplatte (gerechnet 343 N), die Dose bleibt im Griff |

Nach jedem Fehler steht der Arm in Ruhe und hat nichts berührt. Nur beim Not-Halt fällt er, denn dabei ist der Strom weg ([`fallsicherheit.md`](fallsicherheit.md)). Danach gibt niemand von selbst wieder frei.

### Was die Probeläufe gezeigt haben

**1. Der Arm streifte den Tisch.** Er hängt am Greifpunkt bis 5,5 mm unter der geplanten Bahn, und die Prüfung fragte nur, ob sich etwas berührt. MuJoCo meldete auf 2 von 34 freien Fahrten Stöße mit 15 und 35 N, einmal auf dem Weg zum Suchblick, einmal zurück nach Ruhe.

- Jetzt lässt jede freie Fahrt 10 mm Luft, und auch Vorgriff, Anfahrt und Anheben halten sie ein.
- Der Greifpunkt liegt 6 cm über dem Tisch statt in halber Höhe des Gegenstands. Beim Becher war der Arm der Platte an drei der zehn Plätze auf 3 bis 4 mm nahe.

**2. Zu knappe Bahnen nur auszusortieren reichte nicht.** OMPL sucht zufällig und kürzt seine Bahnen, bis sie an den Hindernissen entlangstreichen. In einem abgebrochenen Lauf fand sich in sieben Versuchen keine passende Bahn, und ein Griff fiel aus. Jetzt plant MoveIt mit einem Tisch, der 10 mm dicker ist. Gemessen an den zehn Plätzen, je vier Planungen:

| Fahrt | vorher brauchbar | mit dickerem Tisch |
| --- | --- | --- |
| Ruhe zum Suchblick | 25 von 40 | 39 von 40 |
| Vorgriff nach Ruhe | 20 von 40 | 30 von 40 |

Die übrigen 11 kommen der Glocke des Roboters zu nah (7) oder starten so tief am Tisch, dass der dickere Tisch schon im Weg ist (4). Für sie plant `Looker.drive` noch bis zu zwölfmal ohne ihn. Dabei darf Pilz nur einmal ran, denn er plant für dieselbe Fahrt immer dieselbe Bahn. Beim zweiten Anlauf kam sie zwölfmal hintereinander und war jedes Mal zu knapp.

**3. Eine gedrehte Schachtel war oft nicht greifbar.** Nur flach an einer Seite erreicht der Arm 40 % der Drehungen. Zuerst waren deshalb bis 30° Schräge über die schmale und 15° über die lange Seite erlaubt, damit 85 %. Dann wären 7 der 30 Schachteln der Serie schon rechnerisch ausgefallen. Nachgerechnet hält sie aber in jeder Drehung. Größtes Rutschen beim Heben und Tragen, 20 N je Finger, 1 mm neben der Mitte gegriffen:

| Schräge zur schmalen Seite | Reibwert 0,4 | 0,6 | 0,8 | 1,0 |
| --- | --- | --- | --- | --- |
| 0 bis 20° | dreht sich gerade, 0,2 mm | dreht sich gerade, 0,2 mm | dreht sich gerade, 0,2 mm | bleibt bis 7° schräg, 0,3 mm |
| 25 bis 30° | dreht sich gerade, 0,2 mm | dreht sich gerade, 0,2 mm | dreht sich gerade, 0,9 mm | verkantet, 2,2 mm |
| 35 bis 50° | bis 35° gerade, dann über Eck, 0,2 mm | sitzt über Eck, 0,2 mm | sitzt über Eck, 0,2 mm | sitzt über Eck, 0,2 mm |

Über die lange Seite sitzt sie ab 15° ebenso fest über Eck. Bei 5 bis 10° verkantet sie und rutscht bis 1,6 mm. Jetzt ist jede Richtung erlaubt, die flachste geht vor, und geneigte Griffe kommen zuletzt. So ist für 300 von 300 gerechneten Stellungen ein waagrechter Griff da.

**4. Gerade Bahnen scheitern selten an einer Gelenkgrenze.** Pilz lehnte in allen Läufen zusammen 7 von rund 790 geraden Bahnen ab, weil ein Gelenk seine Beschleunigungsgrenze durch Rechenrauschen leicht überschritt, meist um 0,4 bis 11 %. An Platz 9 traf es beim Zustellen 9 von 45 Bahnen. Jetzt wird dieselbe Gerade mit halbem Tempo noch einmal geplant. Damit gelangen alle 9.

**5. Die eigene Prüfung nahm immer eine waagrechte Hand an.** Bei einem geneigten Griff hing der Gegenstand in ihrem Modell schief und schien dem Tisch zu nah. Eine gute Bahn fiel deshalb durch. `held_surface` kennt jetzt die Neigung. Dabei kam heraus, dass ein geneigt gegriffener Gegenstand in „Tragen am Tisch“ wirklich schief hängt. An allen zehn Plätzen gibt es aber waagrechte Griffe, sie gehen jetzt vor.

### Grenzen

- **Nur gerechnet.** Reibwert 0,6, Massen und Kontakt sind Annahmen, siehe M2 und M4. Die Schachtel ist starr. Ob eine Pappschachtel mit 20 N über Eck Dellen bekommt, zeigt erst G5.
- **Drei Formen, freier Tisch, ein Gegenstand.** Nachbarn, schmale Lücken und Schachteln über 65 mm Breite sind nicht dabei.
- **Künstliche Tiefenbilder** ohne Glanz und Löcher, siehe `roboterarm_nachmessen`.
- **Die Kräfte der Stöße** sind Anhaltswerte. Sie hängen von der Härte des Kontakts in `mujoco.yaml` ab.

### Befunde

- **MoveIt 2.12.4 kann abstürzen, wenn der Arm keine Winkel meldet.** Beim bloßen Planen mit nicht freigegebenem Arm (Winkel NaN) endete `move_group` mit einem Speicherfehler, sobald ein Start in einer Kollision stand (`CheckStartStateCollision`). Mit freigegebenem Arm kam das in 16 solchen Fällen nicht vor. MoveIt sieht dort die aktuelle Stellung an, nicht die angefragte. `Looker.drive` fragt MoveIt ohne gültige Winkel jetzt gar nicht erst.
- **Stöße und Verkanten hätte die Regel-Attrappe nicht gezeigt.** Sie kennt beides nicht.
- **`contracts/gelenke.md`** nannte für „Tragen am Tisch“ einen Gegenstand „in halber Höhe gegriffen, höchstens 6 cm über seinem Boden“. Die Grenze von 6 cm gilt weiter, die halbe Höhe nicht mehr. Nach Zustimmung der Person am 24.12.2026 angepasst und nachgerechnet: Zur Platte sind es jetzt 79,8 statt 82,3 mm, zum Rumpf unverändert 37 mm.

### Offene Punkte

- **Am echten Greifer (G5):** eine Pappschachtel mit 20 N flach und über Eck greifen und nach Dellen sehen.
- **„Tragen am Tisch“ bei geneigtem Griff:** Die Haltung ist fest, der Gegenstand hängt dann schief. Zu klären ist, ob sie der Neigung folgen soll.
- **Kalibrierung und `ablauf_planung.py`** planen noch ohne den Abstand von 10 mm. Beide bestehen, und beide prüfen jede Bahn auf Berührung.
- **`test_greifer.py` fällt unter Last häufiger aus als gedacht:** am 24.12.2026 zweimal in vier Durchgängen, in denen zwei Testläufe gleichzeitig liefen, einzeln nie. Der Vorschlag aus M4 gilt weiter.

### Frage an die Person

Darf `mujoco/c6-griffserie` nach `main`, als Vorspulen ohne Zusammenführungscommit? Mit dabei ist der Commit mit der Zustimmung zu T4 (b6d72dc). Antwort vom 24.12.2026: ja.

## Massen aus dem CAD und Silikonbacken

Stand: 01.01.2027, Zweig `mujoco/cad-massen-silikon` von `main` mit Commit a187039. Der Besitzer hat sein CAD-Modell des Arms übergeben (`HomeMy_Arm_rechts`, Fusion, 01.01.2027, mit Massen, Schwerpunkten und Trägheiten) und die Backen beschrieben: aus vollem Silikon gegossen, Shore A 32 (die Skala hat er am 02.01.2027 bestätigt). Für die Reibung sollten Näherungswerte gesucht werden.

### Kurz

- **Der Arm ist laut CAD schwerer als angenommen:** 2,93 statt 2,50 kg ab J1. Jede Momentgrenze reicht weiter, und in jedem Ausfall hält der Arm oder senkt sich langsam ab.
- **Silikon greift auf glatten, runden Dingen schlechter als gedacht.** Gemessen an Silikon dieser Härte sinkt der Reibwert mit dem Druck, auf Stahl bis 0,26. Bisher galt 0,6 für alles.
- **Die Dose hält bei 20 N noch mit 2,3-facher statt 5-facher Reserve.** Im ungünstigen Fall rutscht sie.
- **Die Griffserie C6 schafft nur noch 74 von 90 Griffen,** verlangt sind 81. Das liegt am Umsehen vom 26.12.2026, nicht an diesen Werten. Alle anderen Abläufe bestehen.
- **Der Reibwert muss gemessen werden,** bevor der Greifer etwas Wertvolles trägt. Ein Versuch mit zwei Litern Wasser und einer Kofferwaage genügt, siehe unten.

### Massen

| Glied | bisher | CAD | Schwerpunkt bisher | Schwerpunkt CAD |
| --- | --- | --- | --- | --- |
| Segment 1 | 0,430 kg | 0,626 kg | 0 / 0 / −45 mm | 0 / 1 / −44 mm |
| Segment 2 | 0,500 kg | 0,613 kg | 0 / 0 / −66 mm | 0 / −7 / −66 mm |
| Segment 3 | 0,540 kg | 0,560 kg | 0 / 0 / −157 mm | 0 / 5 / −162 mm |
| Segment 4 | 0,350 kg | 0,341 kg | 0 / 0 / −82 mm | 0 / −1 / −83 mm |
| Segment 5 | 0,350 kg | 0,340 kg | 0 / 0 / −45 mm | 4 / 0 / −47 mm |
| Hand mit Greifer und Kamera | 0,330 kg | 0,452 kg | 0 / 7 / −93 mm | 0 / 9 / −94 mm |

- **Umrechnung:** Das CAD zeichnet den Arm mit J5 auf −90° und um 90° gedreht. Die Werte sind in die Rahmen des URDF umgerechnet. Dazu kommen die Trägheitstensoren in `mujoco.yaml`, vorher waren sie aus den Kollisionskörpern geschätzt.
- **Plausibel:** Die Motoren stehen mit 405 g (RS02) und 310 g (RS00) darin, die Druckteile massiv mit 1,23 g/cm³. Mit weniger Füllung gedruckt ist der Arm leichter. Die früheren 2,50 kg könnten daher kommen. Einmal wiegen klärt es: Ab J1 müssten es 2,93 kg sein.
- **Nicht übernommen:** die Masse der Finger. Im CAD hat jedes Teil des Greifers dieselbe mittlere Dichte von 2,17 g/cm³, Silikon wie Stahl. Die Summe der Hand mag stimmen, die Aufteilung nicht.
- **`grasp_point`** steht jetzt in `sim.yaml` wie im URDF. Damit ist der Vorschlag aus M1 erledigt.

Was die Motoren damit tragen, gerechnet wie in [`treiber.md`](treiber.md), mit 0,85 kg am Greifpunkt:

| Gelenk | braucht bisher | braucht jetzt | Grenze | Reserve jetzt |
| --- | --- | --- | --- | --- |
| J2, am Gelenk | 12,9 Nm | 13,7 Nm | 20 Nm | 1,46-fach |
| J3 | 4,8 Nm | 5,1 Nm | 6 Nm | 1,18-fach |
| J4 | 4,8 Nm | 5,1 Nm | 6 Nm | 1,18-fach |
| J5 und J6 | 1,95 Nm | 2,07 Nm | 3 Nm | 1,45-fach |

J4 gibt in der ungünstigsten Stellung ab 1,19 kg nach, vorher ab 1,27 kg. Zu schwer ist ein Gegenstand ab 0,95 kg, das passt weiter. Nach der 1,5-fachen Regel aus `motoren.yaml` kämen J2 auf 4,5 statt 4,0 Nm am Motor und J5 und J6 auf 3,5 statt 3,0 Nm. Geändert ist dort nichts, das sind Sicherheitswerte.

### Was über die Reibung zu finden ist

Passende Messwerte gibt es an Dragon Skin 30, einem Silikon mit Shore A 30 ([Meccanica 58, 2023](https://doi.org/10.1007/s11012-023-01719-5), Tabelle 2, frei zugänglich). Trocken, sauber, gleitend:

| Druck | Stahl, 20 °C | Pappe, 20 °C | Acrylglas, 10 °C |
| --- | --- | --- | --- |
| 12 kPa | 0,63 | 0,71 | 0,57 |
| 35 kPa | 0,45 | 0,62 | 0,39 |
| 59 kPa | 0,36 | 0,58 | 0,33 |
| 83 kPa | 0,30 | | |
| 106 kPa | 0,26 | | |

- **Je mehr Druck, desto kleiner der Reibwert.** Die Kraft, die das Silikon seitlich überträgt, nähert sich auf Stahl einer Grenze von etwa 42 kPa. Fester zudrücken hilft dann kaum noch.
- **Zweite Quelle:** An Backen aus demselben Silikon hielten glatte mehr als geriffelte, trocken und nass ([Int. J. Adv. Manuf. Technol., 2025](https://doi.org/10.1007/s00170-025-16625-1)).
- **Kippversuche täuschen:** Liegt ein Gegenstand nur mit seinem Gewicht auf, ist der Druck winzig und der Reibwert zu gut.

### Was das für diese Backen heißt

Im CAD hat die Backe Stege von 2,5 mm Breite mit 0,6 mm tiefen Rillen dazwischen und in der Mitte ein Schraubenloch. Anliegen kann die Hälfte ihrer 634 mm². Gerechnet ist sie als Silikonschicht auf starrem Finger (Elastizitätsmodul 1,24 MPa aus Shore A 32), mit den Messwerten von oben:

| Gegenstand bei 20 N | liegt auf | Druck | Reibwert |
| --- | --- | --- | --- |
| Dose oder Becher, 65 mm, glatt | 69 mm² | 290 kPa | 0,11, weit außerhalb der Messwerte |
| dieselbe Dose, Backe ohne Rillen und ohne Loch | 139 mm² | 143 kPa | 0,20 |
| ebene Wand der Pappschachtel | 317 mm² | 63 kPa | 0,57 |

Die Rechnung für die Dose reicht über die Messwerte hinaus und rechnet mit gleitender Reibung. Haften ist meist besser. Deshalb gilt als Näherung der kleinste wirklich gemessene Wert, und die 0,12 rechnet die Studie als ungünstigen Fall mit:

| Wert in `greifer.yaml` | bisher | jetzt | Vermerk |
| --- | --- | --- | --- |
| `reibwert`, glattes Metall, Glas, Kunststoff | 0,6 | 0,25 | Näherung aus der Messung bei 106 kPa |
| `reibwert_je_art`, Pappe | 0,6 | 0,55 | Näherung aus der Messung bei 59 kPa |
| `steifigkeit_n_mm` | 30 | 24 | Gestänge 30 N/mm (Annahme), dahinter die Backe mit 128 N/mm |

### Greifkraft neu gerechnet

`ros2 run roboterarm_mujoco studie`, kleinste Kraft je Finger beim Tragen und Reserve der 20 N:

| Fall | Dose 0,40 kg | Becher 0,25 kg | Schachtel 0,20 kg |
| --- | --- | --- | --- |
| bisher, Reibwert 0,6 | 3,9 N, 5,1-fach | 3,0 N, 6,8-fach | 2,5 N, 8,1-fach |
| **Vorgabe: 0,25 glatt, 0,55 Pappe** | **8,9 N, 2,3-fach** | **6,1 N, 3,3-fach** | **2,6 N, 7,8-fach** |
| Masse +30 % | 11,5 N, 1,7-fach | 7,8 N, 2,6-fach | 3,3 N, 6,1-fach |
| Reibwert 0,12 für alles | 18,2 N, 1,1-fach | 12,3 N, 1,6-fach | 9,7 N, 2,1-fach |
| ungünstig: 0,12 und Masse +30 % | 23,5 N, **hält nicht** | 15,9 N, 1,3-fach | 12,5 N, 1,6-fach |

- **Die Steifigkeit zählt weiter kaum:** 12 oder 48 N/mm ändern die Kraft um höchstens 0,1 N.
- **Stromausfall beim Tragen am Tisch:** Die Dose schlägt auf und fällt jetzt aus den Backen. Mit Reibwert 0,6 blieb sie darin.
- **Die Empfehlung aus M4,** Becher mit 9 N und Schachtel mit 7 N zu greifen, gilt für den Becher nicht mehr. Bis zur Messung bleibt es bei 20 N für alles.

### Abläufe mit den neuen Werten

Mit MuJoCo, im Gleichtakt, wenn nichts anderes dabeisteht. Gelaufen ist die Serie auf `main` mit Commit 640f7e3 und dazu der Bodenkorrektur der Karte (7b74982, noch nicht auf `main`), die übrigen Abläufe auf 640f7e3 oder a187039, dazwischen liegt nur der Akku-Schutz. Ohne die Bodenkorrektur hält der Arm die Unterseite des 3 cm dicken Prüftischs für den Boden und findet auch mit den alten Werten viele Griffe nicht.

| Ablauf | Ergebnis |
| --- | --- |
| `ablauf_sim.py`, `ablauf_planung.py`, `ablauf_kalibrierung.py`, `ablauf_nachmessen.py` | alles in Ordnung |
| `ablauf_halten.py`, nach echter Uhr | alles in Ordnung, 116 Prüfungen. Auch der schwerere Arm hält bei jeder Ursache oder senkt sich langsam ab, höchstens mit 0,48 rad/s |
| `ablauf_auftrag.py` | alles in Ordnung, mit dem Körpermodell des HomeMy (`ROBOTERARM_KOERPER`): Dose und Schachtel mit MuJoCo, der Becher mit der Attrappe, geholt, gefahren und abgestellt. Mit dem Beispielmodell dieses Repos geht es nicht, auch nicht auf `main`: Dessen Glocke steht der Fahrhaltung im Weg |
| `ablauf_greifen.py` | alles in Ordnung: 10 von 10 Griffen, jeder Fehlerfall endet im Halt. Mit der Attrappe ebenso, nur rutschte dort die 1,2-kg-Dose beim Anheben heraus, siehe unten |
| `ablauf_serie.py`, Fehlerfälle | acht enden im Halt, der Not-Halt schaltet die Motoren wie gewollt ab. Zwei Meldungen sind falsch, siehe unten |
| `ablauf_serie.py`, 90 Griffe | **74 von 90, verlangt sind 81** |

**Die Griffserie reicht damit nicht mehr. An Massen und Silikon liegt es nicht:**

- **Der Griff hält.** Mit den neuen Werten fasste der Greifer in Serie und Wiederholungen 86-mal zu, und 86-mal blieb der Gegenstand fest. Der Arm stieß nirgends an.
- **Es scheitert am Umsehen,** davor oder danach:

| Woran | Griffe |
| --- | --- |
| Auf dem Weg zum Griff blieb Raum, den die Kamera nicht gesehen hat | 5 |
| Für jeden Griff stand laut Karte etwas im Weg, obwohl auf dem Tisch nur der Gegenstand stand | 4 |
| Kein Vorgriff gefunden | 2 |
| Lage um 5,2 und 8,5 mm falsch gemessen, erlaubt sind 5 mm. Gegriffen hat er trotzdem | 2 |
| Schachtel 70 statt 66 mm breit gegriffen | 1 |
| Nach dem Abstellen kein Weg zurück nach Ruhe | 2 |

- **Gegenprobe:** Die 11 Griffe, die im ersten Anlauf misslangen, liefen noch einmal mit beiden Werten. Mit den alten gelangen 5, mit den neuen 6, und die Gründe waren dieselben.
- **Seit dem 24.12.2026 ist die Aufgabe schwerer.** Damals kannte die Planung den Tisch und alles rundherum, und 90 von 90 Griffen gelangen. Seit dem 26.12. gilt alles als belegt, was die Handkamera nicht selbst gesehen hat.

**Der Arm kann stecken bleiben.** Dreimal, einmal davon mit den alten Werten, stand nach dem Loslassen eine belegte Zelle der Karte näher als 10 mm am Arm. Dann findet er keinen Weg mehr mit 10 mm Luft, weder nach Ruhe noch zum nächsten Blick. In der Serie konnten deshalb nach Griff 78 zwölf Griffe nicht beginnen. Sie sind in neuen Läufen nachgeholt und zählen oben mit diesem Anlauf. Am echten Roboter bliebe der Arm über dem Tisch stehen, bis jemand hilft. Er hält dabei, er fällt nicht.

**Schwere glatte Dinge rutschen, bevor der Arm sie wiegt.** Bei 20 N je Finger und Reibwert 0,25 halten die Backen 1,02 kg. Die 1,2-kg-Dose fiel in der Attrappe beim Anheben auf den Tisch zurück, der Arm brach ab und meldete das. In MuJoCo rutscht sie so langsam, dass er sie noch als zu schwer erkennt. Der Fehlerfall „zu schwer“ in `ablauf_greifen.py` nimmt deshalb jetzt eine Schachtel mit 1,2 kg, Pappe halten die Backen bis 2,2 kg. Verlangt ist dasselbe wie vorher: auf 0,1 kg genau erkannt und wieder abgestellt.

**Zwei falsche Meldungen:**

- Steht an der gemeldeten Stelle nichts, sagt der Arm „zugestellt“ statt „nicht gefunden“, auch mit den alten Werten. Ein einziger zweifelhafter Blick genügt dafür. Das ist offen.
- Eine 4-kg-Dose meldete er als „etwa 1,2 kg“: Die Backen rutschten an ihr hoch, und die Motoren spürten nur die Reibung. Behoben: Ab 1,0 kg sagt er jetzt „mindestens“ (`rutscht_ab_kg` in `gewicht.yaml`, Zustimmung des Besitzers vom 01.01.2027). Ab wann etwas zu schwer ist, bleibt gleich. Die Abläufe nehmen „mindestens“ dafür nur noch über 2 kg hin, darunter muss das Gewicht auf 0,1 kg stimmen.

Die Karte gehört nicht zu diesem Zweig. Auf `claude/geisterpunkte` liegt ein Versuch gegen „für jeden Griff steht etwas im Weg“.

### So lässt sich die Reibung zu Hause messen

Der Versuch trifft Form und Druck wie am Greifer bei 20 N. Nötig sind eine Backe, der Gegenstand, 2 kg Gewicht (zwei Liter Wasser) und eine Kofferwaage.

1. Dose auf die Seite legen und gegen Rollen sichern, zum Beispiel zwischen zwei Büchern.
2. Backe mit den Rillen nach unten oben auf die Dose legen, die Rillen längs der Dose, so wie sie im Greifer anliegt.
3. Die 2 kg mittig auf die Backe stellen. Ein Brettchen dazwischen hilft.
4. Die Backe mit der Kofferwaage langsam längs der Dose ziehen, bis sie rutscht, und die Anzeige ablesen. Dreimal.
5. Reibwert = Anzeige in kg geteilt durch 2.

Dasselbe mit Becher und Schachtel, einmal mit sauberer und einmal mit staubiger Backe.

| Anzeige | Reibwert | Bedeutung |
| --- | --- | --- |
| unter 0,3 kg | unter 0,15 | Die Dose rutscht bei 20 N beinahe. Backen ändern |
| um 0,5 kg | 0,25 | wie hier angenommen |
| ab 0,8 kg | ab 0,4 | gut, mehr als dreifache Reserve |

**Backen verbessern:** Nach derselben Rechnung halten beide Backen zusammen die glatte Dose bei 20 N so:

| Backe | hält |
| --- | --- |
| wie im CAD, mit Rillen und dem Schraubenloch in der Mitte | 4,5 N, das sind 0,46 kg |
| glatt gegossen, Loch in der Mitte | 6,8 N, 0,69 kg |
| glatt gegossen, Loch neben der Auflage | 8,1 N, 0,83 kg |
| ebenso, Silikon mit Shore A 10 | 10,4 N, 1,06 kg |

- **Das Loch zählt mit.** Es hat 5,9 mm Durchmesser und sitzt genau dort, wo die Dose anliegt. Bis zum 02.01.2027 standen hier 8,1 N für jede glatte Backe, das gilt aber nur ohne das Loch. Mit den Rillen von heute hilft es wenig, die Dose 9 mm daneben zu fassen: 4,9 statt 4,5 N.
- **Flacher Schraubenkopf:** Die Mulde ist 3,2 mm tief. Der Kopf einer Zylinderschraube M3 ist 3 mm hoch, und die Dose drückt sich rund 0,3 mm ein. Er könnte also anliegen. Ein Linsenkopf mit 1,65 mm hat Luft. Im CAD fehlt die Schraube.
- **Fester zudrücken hilft kaum:** 28 statt 20 N halten nur 15 % mehr.

Der Versuch zeigt, ob das stimmt.

### Offene Punkte

- **Das Armmodell zeigt noch das CAD vom 19.12.2026.** Im neuen liegt die J2-Achse 2 mm höher (J2 bis J4 290,9 statt 288,9 mm), der J1-Motor 7 mm höher, und der J2-Halter ist neu. Die Glieder ab J3 sind gleich. So wird der Arm gebaut (Besitzer, 01.01.2027), das Armmodell zieht in einem eigenen Schritt nach (`tools/cad/`). *Erledigt am 02.01.2027, siehe nächster Abschnitt.*
- **Die Griffserie C6 und das Steckenbleiben nach dem Loslassen:** siehe oben, zu klären an der Karte (D2a).
- **Momentgrenzen von J2, J5 und J6:** siehe oben, zu entscheiden mit A5.

## Neues Armmodell aus dem CAD vom 01.01.2027

Stand: 02.01.2027, Zweig `mujoco/armmodell-cad-2027`, aufgesetzt auf die Reparatur der Kameramessung (7c11b3c) und `main` mit Commit 1f99c73. Der Besitzer baut den Arm nach seinem CAD vom 01.01.2027 (Entscheidung vom selben Tag). Das Armmodell, die Gelenkgrenzen und alles, was daraus gerechnet ist, ziehen damit nach.

### Kurz

- **Das Armmodell zeigt jetzt den Arm, der gebaut wird.** Seine sechs Achsen stimmen auf 0,004 mm mit dem MuJoCo-Modell des Besitzers überein. J2 liegt 2 mm höher, der J1-Motor 7 mm, ab J3 ist alles gleich.
- **J2 endet bei 102° statt 105°** (Entscheidung des Besitzers vom 01.01.2027). Ab 110,5° berührt der Oberarm die Basis, der Treiber schaltete bisher erst bei 111° ab. Am alten CAD war es noch enger, 108,5°. Aufgefallen ist es nie, weil das Prüfwerkzeug nur Nachbarglieder kannte.
- **Alle Prüfungen bestehen,** 1427 ohne Fehler. Ebenso alle Abläufe außer der Griffserie, die schon vorher nicht reichte.
- **Ein Absturz der Kameramessung ist behoben.** Der Fehler steckte schon auf `main`, mit dem neuen Armmodell brach er jeden der ersten drei Läufe mit Fehlerfällen ab. Seit der Reparatur vom 02.01.2027 laufen sie durch.
- **Der neue Arm passt an den HomeMy,** wenn die J1-Achse wie geplant 26 cm neben der Robotermitte sitzt. Die Halteplatte im CAD ist nur ein Ansatz, die Adapterplatte zum Hublift ist noch nicht entworfen (Angabe des Besitzers vom 02.01.2027).

### Neu gerechnet

Zur Gegenprobe liefen die Werkzeuge auch mit dem alten Arm und dem Körpermodell des HomeMy. Dabei kamen genau die bisherigen Tabellen heraus.

| Datei | Ergebnis mit dem neuen Arm |
| --- | --- |
| `blicke.txt` | 12634 statt 12911 Blicke, J2 bis 98° statt 101°, also 4° vor der neuen Grenze |
| `standplatz.yaml` | Die empfohlenen Abstände bleiben bis 1,00 m Höhe gleich, bei 1,05 m sind es 46 statt 43 cm |
| `abstellen.yaml` | 0,80 m: 8 bis 17 statt 8 bis 14 cm hinter der Kante. 0,95 m: nur noch 11 statt 8 bis 11 cm. So steht es auch in `contracts/auftrag.md` (Zustimmung des Besitzers vom 02.01.2027) |
| `lagen_wand.yaml` | bleibt. Die 24 Lagen sind mit dem neuen Arm frei und treffen auf 0,65 mm, neu ausgewählte nur auf 0,78 mm |
| SRDF | bleibt. Fuß und Oberarm berühren sich jetzt in keiner zufälligen Stellung mehr, MoveIt prüft das Paar trotzdem weiter |

### Angepasste Prüfungen

Neun Prüfungen der Bahnplanung nannten Zahlen des alten Arms. Geändert sind sie mit Zustimmung des Besitzers vom 02.01.2027:

| Prüfung | Änderung |
| --- | --- |
| „Tragen am Tisch“, vier Prüfungen | Greifpunkt 142 statt 140 mm über der Platte, der Gegenstand 81,8 statt 79,8 mm, zum Körper 35,4 statt 37,1 mm |
| Breite der Fingerspitzen | erwartet 72 statt 75 mm, gleiche Toleranz. Im CAD sind sie unverändert, das vereinfachte Netz ist neu |
| Standplatz bei 1,05 m | 46 statt 43 cm |
| `test_aufrecht.py`, Luft um einen Weg | misst jetzt den wirklichen Abstand wie beim Fahren. Vorher zählte ein in jede Richtung um 10 mm größerer Quader, schräg über Eck also bis zu 17 mm. Daran scheiterten auch mit dem alten Arm 2 von 60 Wegen, mit dem neuen 4 von 58, alle mit mindestens 11,9 mm Luft |
| `test_umsehen.py`, genaue Prüfung der Blicke | 240 statt 80 Stichproben, weil knappe Fälle seltener geworden sind. Fälschlich frei war keiner von 720 |
| `test_umsehen.py`, sichere Blicke zuerst | andere Szene, 0,85 statt 0,92 m hoch. In der alten kam der Fall mit dem neuen Arm nicht mehr vor. Gleiche Schwellen |

### Abläufe mit dem neuen Arm

| Ablauf | Ergebnis |
| --- | --- |
| `ablauf_halten.py`, nach echter Uhr | alles in Ordnung, 134 Prüfungen, auch mit der neuen Meldung der Gelenkwinkel |
| `ablauf_sim.py`, `ablauf_planung.py`, `ablauf_kalibrierung.py`, `ablauf_nachmessen.py` | alles in Ordnung |
| `ablauf_greifen.py` mit MuJoCo | alles in Ordnung, 10 von 10 Griffen |
| `ablauf_auftrag.py` mit MuJoCo und dem Körpermodell des HomeMy | alles in Ordnung, Dose und Schachtel |
| `ablauf_serie.py`, die ersten 30 Griffe | 22 gelingen. Zugefasst hat der Greifer 23-mal, gehalten immer, angestoßen ist nichts. Die 8 anderen scheiterten am Umsehen, 5 davon an denselben Stellen wie mit dem alten Arm. Drei Griffe liefen zweimal: Beim ersten Mal war der Rechner überlastet, und der Greifer-Treiber verlor seinen Servo |
| `ablauf_serie.py`, Fehlerfälle, nach der Reparatur der Kameramessung | acht enden im Halt, auch „Schachtel rutscht heraus“, 1,2 und 4 kg, an denen die Messung vorher abstürzte. Der Not-Halt schaltet die Motoren ab, nach einem schrägen Griff kam der Arm aber nicht ganz zur Ruhe, siehe unten. Einmal von 44 lehnte die Bahnplanung den geraden Rückzug ab, mit halbem Tempo gelang er sofort. Die falsche Meldung „zugestellt“ kommt wie mit dem alten Arm |

**Sieht der neue Arm schlechter?** In der Serie sah es zuerst so aus, mit dem alten Arm waren es in derselben Runde 25 von 30. Eine größere Stichprobe ohne Bahnplanung und Physik (`tools/nachmessen/serie.py`, je 40 gewürfelte Fälle) spricht dagegen:

| Reihe | alter Arm | neuer Arm |
| --- | --- | --- |
| Flächen verschiedener Höhe | 40 von 40 | 39 von 40 |
| Tische | 40 von 40 | 40 von 40 |
| vollgestellte Flächen | 25 von 29 möglichen | 27 von 28 möglichen |

**Not-Halt nach einem schrägen Griff.** Hält der Arm die Dose um 20° geneigt, dreht sich nach dem Sturz auf den Tisch manchmal noch ein Gelenk mit bis zu 0,1° je Sekunde weiter, und die Prüfung „der Arm liegt still“ schlägt an. Das ist die weiche Haftreibung von MuJoCo (`haftreibung` in `mujoco.yaml`), ein echtes Gelenk bleibt stehen. Mit dem neuen Arm hat es nichts zu tun: Nachgerechnet an je 45 leicht verschiedenen schrägen Griffen kriechen alter und neuer Arm beide in 6 Fällen und gleich schnell. Nach einem waagrechten Griff liegt der Arm jedes Mal still. Die Prüfung ist unverändert.

### Offene Punkte

- **Anbau am HomeMy:** Steht die Adapterplatte vom Linearwagen zu J1 fest, ist die Anbaulage im Repo des HomeMy anzupassen. Näher als 26 cm an der Robotermitte wird es in der Ruhe an der Glocke eng: 12 mm sind es bei 26 cm, 7 mm bei 25,5 cm und 2 mm bei 25 cm.
- **Falsche Meldung „zugestellt“,** wenn an der Stelle nichts steht: wie im Abschnitt davor.
- **Griffserie C6:** wie im Abschnitt davor, zu klären an der Karte (D2a).
