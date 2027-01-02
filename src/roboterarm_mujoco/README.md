# roboterarm_mujoco

MuJoCo als zweite, freiwillige Physik der Simulation. Treiber, Wächter, CAN-Protokoll, Regler und MoveIt bleiben, wie sie sind. MuJoCo rechnet nur, was hinter den simulierten Motoren passiert: die gekoppelte Bewegung aller Glieder mit Reibung, Rotorträgheit und Anschlägen, dazu Finger, Tisch und Gegenstände mit echtem Kontakt.

Auftrag und Stufen: [`docs/mujoco_konzept.md`](../../docs/mujoco_konzept.md). Ergebnisse: [`docs/mujoco_bericht.md`](../../docs/mujoco_bericht.md).

Es ist kein echter Bus und kein echter Motor beteiligt.

## Start

```bash
ros2 launch roboterarm_bringup sim.launch.py physik:=mujoco
```

Vorgabe bleibt `physik:=attrappe`. Die `*_sim.launch.py` reichen `physik` durch. Fehlt MuJoCo, bricht das Programm mit Meldung ab und fällt nie still auf die Attrappe zurück.

| Startdatei | ohne `physik` | mit `physik:=mujoco` |
| --- | --- | --- |
| `sim`, `kalibrierung_sim` | `attrappe` | `attrappe_mujoco`: nur der Arm |
| `planung_sim`, `nachmessen_sim` | `attrappe` | `welt_mujoco`: Arm, Greifer, Tisch und Körper des Roboters |
| `greifen_sim` | `attrappe`, `greifer_attrappe` | `welt_mujoco`, dazu die Gegenstände |

```bash
ros2 launch roboterarm_bringup greifen_sim.launch.py physik:=mujoco
```

`welt_mujoco` ersetzt Motor- und Greifer-Attrappe in einem Programm, denn zwei Prozesse können sich kein MuJoCo-Modell teilen. Darin laufen beide Knoten unter ihren bisherigen Namen, der Servo des Greifers liegt am selben Pfad (`greifer_geraet`). Der Greifer-Treiber ist der echte. Anders ist nur:

- Die Mechanik des Greifers rechnet im Takt des Arms, auch im Gleichtakt.
- Auf `sim/nutzlast` sendet der Greifer nichts. Der Gegenstand hängt wirklich an den Fingern und zählte sonst doppelt.
- `sim/gegenstaende_lage` ist neu: `[Art, Name, x, y, z, qx, qy, qz, qw, Zustand]` je Gegenstand, die Mitte im Rahmen `arm_base_link`. `sim/gegenstaende` kann nicht ausdrücken, dass etwas gekippt ist.
- `sim/stoesse` ist neu: `[Teil des Arms, worauf, Anzahl, größte Kraft N, zuletzt bei s]`, sobald der Arm Tisch, Körper oder sich selbst mit mehr als 2 N berührt. Beim ersten Mal kommt dazu eine Warnung. Der Gegenstand im Griff zählt nicht. Die Kräfte sind nur Anhaltswerte, sie hängen von der Härte des Kontakts ab.
- Die Fläche fährt, wenn der Roboter fährt: `sim/umgebung`, JSON `[m weiter weg, m höher]`. Alles, was darauf und daneben steht, fährt mit, in der Physik, im Tiefenbild und in der Greifer-Attrappe. Was der Greifer hält, bleibt beim Arm.

Auch der Arm allein lässt sich so starten, mit Körper und Fingern, auf Wunsch ohne Tisch:

```bash
ros2 launch roboterarm_bringup sim.launch.py physik:=mujoco greifer_geraet:=/tmp/roboterarm_greifer_attrappe tisch:=false
```

## Ansicht

```bash
ros2 launch roboterarm_bringup sim.launch.py physik:=mujoco ansicht:=true
```

Öffnet den passiven Viewer von MuJoCo und zeigt den Arm so, wie ihn die Physik gerade rechnet, mit den Netzen aus der CAD. Mit `greifen_sim.launch.py` zeigt er dazu Greifer, Tisch, Gegenstände und die Kontaktkräfte. Oben links stehen Strom, Bus, Motoren in Run, Nutzlast und Zeit. Eine orange Kugel am Greifpunkt zeigt die Nutzlast von `sim/nutzlast`. Sie hat keine Masse und keinen Kontakt.

- Maus: links ziehen dreht, rechts ziehen verschiebt, Rad zoomt.
- Doppelklick wählt ein Glied. Strg und rechts ziehen stößt es an, der Regler hält dagegen, wenn der Arm freigegeben ist.
- Das Fenster braucht einen Bildschirm. Es ist nur zum Ansehen und nie für Prüfungen, denn das Zeichnen kostet Rechenzeit neben der zeitkritischen Simulation.

## Greifen ansehen

```bash
ros2 run roboterarm_mujoco vorfuehrung
```

```bash
ros2 run roboterarm_mujoco vorfuehrung --video griff.mp4
```

Der Arm greift Dose, Becher und Schachtel mit 20 N je Finger, hebt sie 80 mm hoch und stellt sie wieder ab. Die Schachtel verliert er am Ende mit Absicht. Die grünen Pfeile sind die Kontaktkräfte. Ohne `--video` läuft das in einem Fenster in Echtzeit, bis es zugeht. Mit `--video` schreibt es einen Durchgang mit ffmpeg in eine Datei, ohne Fenster.

Die Vorführung braucht kein laufendes ROS und keinen Treiber. Die ganze Kette zeigt `greifen_sim.launch.py` mit `physik:=mujoco ansicht:=true`.

## Studie zur Greifkraft

```bash
ros2 run roboterarm_mujoco studie
```

Sucht für Dose, Becher und Schachtel die kleinste Kraft je Finger, die beim Anheben und beim Tragen hält, und ändert dabei Reibwert, Masse und Steifigkeit. Dazu, was bei Stromausfall am Tisch zuerst worauf trifft. Ausgabe sind Tabellen, mit `--json DATEI` auch die Zahlen. Es dauert knapp eine Minute auf 16 Kernen und braucht kein laufendes ROS. Sind Reibwert und Steifigkeit am echten Greifer gemessen und in `greifer.yaml` eingetragen, rechnet dieselbe Studie mit ihnen. Ergebnisse stehen im Bericht, Abschnitt M4.

## Installation

MuJoCo 4.2.0 vom 16.12.2026. Es braucht Python 3.11 oder neuer und hat keinen rosdep-Schlüssel.

- **Ubuntu 24.04 mit ROS 2 Jazzy aus apt:** eine venv mit `--system-site-packages`, darin `pip install "mujoco==4.2.0" "numpy<2"`. numpy bleibt bei 1.26, weil cv_bridge und OpenCV aus apt mit numpy 2 brechen.
- **Linux-PC mit Ubuntu 26.04:** pixi-Umgebung mit RoboStack Jazzy in `~/venvs/mujoco`, siehe Bericht, Abschnitt M0.
- **Jetson mit Humble und Python 3.10:** MuJoCo 4.2 lässt sich nicht installieren. Das Paket baut trotzdem, seine Prüfungen werden übersprungen.

Ab 4.0 ist `mujoco` ein Metapaket. Der kompilierte Teil heißt `mujoco-core`.

## Inhalt

| Datei | Inhalt |
| --- | --- |
| `modell.py` | baut das Modell bei jedem Start aus URDF, `sim.yaml`, `motoren.yaml` und `mujoco.yaml`. Im Repo liegt keine erzeugte Datei. |
| `arm.py` | `MujocoArm(FakeArm)`: gleiche Schnittstelle wie die Attrappe, nur `step` rechnet MuJoCo |
| `greifer.py` | `MujocoWelt(MujocoArm)`: Arm, Finger, Tisch und Gegenstände in einem Modell. `MujocoGreifer(Greifer)`: Servo und Spindel der Greifer-Attrappe, nur die Fingerkraft kommt aus MuJoCo. `ServoAnschluss`: der Servo am Pseudo-Terminal für den echten Treiber |
| `pruefstand.py` | greift, hebt und hält ohne ROS, in Simulationszeit, für Prüfungen und Vorführung |
| `vorfuehrung.py` | das Programm `vorfuehrung`, siehe oben |
| `studie.py` | das Programm `studie`, siehe oben |
| `ansicht.py` | das Fenster, für den Knoten und die Vorführung |
| `bus_node.py` | `MujocoBusNode(FakeBusNode)` mit `ARM = MujocoArm` |
| `welt_node.py` | `WeltNode(MujocoBusNode)` mit `ARM = MujocoWelt` und im selben Prozess `GreiferSeite(GreiferAttrappeNode)`, der Knoten der Greifer-Attrappe vor derselben Welt |
| `attrappe_mujoco.py` | die Programme `attrappe_mujoco` und `welt_mujoco`, mit Abbruch ohne MuJoCo |
| `traegheit.py` | rechnet die angenommenen Trägheitstensoren aus den Kollisionskörpern |
| `config/mujoco.yaml` | nur neue Werte, jeder mit dem Vermerk „gemessen“, „CAD“ oder „Annahme“ |

## Eine Quelle je Wert

| Wert | Quelle |
| --- | --- |
| Glieder, Achsen, Kollisionskörper, Netze, Greifpunkt | URDF |
| Massen, Schwerpunkte, Reibung, Rotorträgheit, Anschlagsabstand, Takt, Schwerkraft | `roboterarm_sim/config/sim.yaml` |
| Grenzen, Übersetzungen | `roboterarm_robstride/config/motoren.yaml` |
| Steifigkeit je Finger, Reibwert der Pads, Massen der Gegenstände | `roboterarm_greifer/config/greifer.yaml` |
| Weg der Finger, Bogen der Spitzen, Länge der Pads | `kinematik.py` in `roboterarm_greifer` |
| Boden, Tisch, Körper des Roboters, Maße der Gegenstände | `szene.py` und `pruefszene.yaml` in `roboterarm_planning` |
| Trägheitstensoren, Härte von Anschlag und Haftreibung, Form der Finger, Reibwert des Tischs, Kontakt | `config/mujoco.yaml` |
| MIT-Gesetz, Betriebsarten, Überwachung, Momentgrenze | `FakeMotor` in `roboterarm_sim` |
| Steuertabelle, Stromgrenze, Geschwindigkeit und Strommessung des Servos | `Servo` und `Greifer` in `roboterarm_greifer` |

MuJoCo bekommt das fertige Gelenkmoment aus `FakeMotor.drive_torque()` über `qfrc_applied` und den fertigen Spindelweg aus `Greifer.s()`. Ein eigenes Regelgesetz gibt es hier nicht.

## Modell

- Die Welt von MuJoCo ist der Rahmen `arm_base_link`. Der Fuß von J1 liegt im Ursprung.
- Gelenke: Armatur = Rotorträgheit · i², Dämpfung = viskose Reibung · i², Haftreibung = Coulomb · i, beim Zusatzgetriebe von J2 plus `gearbox_coulomb`. i ist die Übersetzung. Bereich = Vertragsgrenze ± 5°.
- Anschläge und Haftreibung sind so hart, wie es der Zeitschritt von 1 ms erlaubt. Mit den Vorgaben von MuJoCo kroch J6 in der Hängestellung 2° in 10 s, und J4 ging 0,4° über den Anschlag.
- Kontakt rechnen nur die Quader und Zylinder des URDF. Die Netze sind nur zum Ansehen.
- Ausgeschlossen ist nur das Paar Fuß und `arm_link1`, mit Grund in `modell.py`. Nicht ausgeschlossen sind:
  - Fuß und `arm_link2` ab J2 104,6°. MoveIt prüft dieses Paar auch.
  - Die Hand gegen Fuß, `arm_link1`, `arm_link2` oder `arm_link3`. Das sind echte Selbstkollisionen.
- Die Nutzlast von `sim/nutzlast` ist eine Punktmasse am Greifpunkt aus dem URDF.

Mit Greifer, Tisch und Gegenständen (`baue_welt`):

- **Finger:** zwei Körper an `arm_link6`, je ein Schiebegelenk quer und eins längs. Das zweite folgt dem ersten über ein Polynom, das den Bogen aus `kinematik.pad_shift` auf 0,04 mm trifft. Ihre Masse ist aus der von `arm_link6` herausgenommen, die Hand wiegt und hängt wie vorher.
- **Hand:** Der Quader des URDF, der den Raum zwischen den Backen füllt, stößt hier nicht an. An seiner Stelle stehen die Finger.
- **Antrieb:** je Finger ein Positionssteller mit der Steifigkeit aus `greifer.yaml` (24 N/mm) zum Spindelweg. Die Spindel hemmt selbst, ein Gegenstand drückt sie nicht auf. Die Fingerkraft ist die Kraft der Steller.
- **Reibung:** Pad gegen Gegenstand 0,6, alles andere 0,4. MuJoCo nähme sonst den größeren Wert beider Körper, deshalb haben die Pads Vorrang (`priority`).
- **Gegen Schleichen:** elliptischer Reibkegel, `impratio` 10 und 5 Durchläufe `noslip` mit dem Verfahren „primal“ von MuJoCo 4.
- **Nachhinken auf Bögen:** Fährt die Hand Bögen, wandert der Gegenstand im Griff ein wenig, auch ohne zu rutschen: 0,2 bis 0,3 mm in 9 s Tragen. MuJoCo gleicht Bewegung im Kontakt mit der Zeitkonstante `solref` aus. Bei den Pads ist sie so klein, wie es der Zeitschritt erlaubt.
- **Gegenstände:** je Art zwei Plätze mit freiem Gelenk. Unbenutzte liegen geparkt unter der Szene. Umfallen, Wegrutschen und Herunterfallen gibt es wirklich, `objects[name].state` meldet es.

## Prüfungen

Im Hauptordner mit `pytest` oder mit `colcon test`. Ohne MuJoCo werden sie übersprungen, bis auf die Prüfung, dass das Programm ohne MuJoCo abbricht.

| Datei | Prüft |
| --- | --- |
| `test_modell.py` | T1 Lagen der Glieder, T2 Haltemomente mit und ohne Nutzlast, Werte aus ihren Quellen, Netze, Ausschlüsse, feste Haltungen ohne Eigenkontakt, kein MuJoCo im Standardweg |
| `test_attrappe_mit_mujoco.py` | T3: die Prüfungen von `test_sim.py` unverändert mit beiden Physiken |
| `test_ruhe_und_fall.py` | T4 Halten in Bereit und Fall ohne Strom, Ersatz für die eine Prüfung der Attrappe, die mit MuJoCo nicht gilt, lange gleich kurze Schritte |
| `test_greifen.py` | T6 Halten, T7 Rutschgrenze, T8 Schieben, T9 Leer, T10 gleiche Läufe, T11 Strom. T9 und T11 auch mit dem echten Treiber `homemy_gripper` am Pseudo-Terminal. Dazu Finger, Szene, Kippen, Verlieren |
| `test_welt_node.py` | der gemeinsame Knoten: Namen, Themen und Dienste wie die beiden Attrappen, Gegenstände setzen, melden und kippen, der Greifer im Takt des Arms. Spricht nur innerhalb des Prozesses |
| `test_start.py` | welche Programme die Startdateien starten, je nach `physik` (T16). Startet selbst nichts |
| `test_vorfuehrung.py` | die Vorführung hebt jeden Gegenstand und verliert nur die Schachtel |
| `test_serie.py` | die Auswertung der Griffserie `ablauf_serie.py`: 90 %, jeder Fehler im Halt, nur neue Stöße zählen |
| `test_studie.py` | Regel und Grenze beim Anheben, Mehrbedarf beim Tragen, 20 N im ungünstigsten Fall, Stromausfall am Tisch |
| `test_programm.py` | Abbruch ohne MuJoCo, Haken in `fake_bus_node.py` |

## Grenzen

- Die Trägheitstensoren sind Annahmen. Gemessen ist keine Trägheit.
- Reibwerte, Steifigkeit der Finger und die Form der Pads sind Annahmen. Die Pads sind glatte Quader ohne ihre Rillen, ihr Reibwert gilt je Art des Gegenstands und hängt nicht vom Druck ab. Gegenstände sind starr. Eine echte Dose gibt nach, ein Pappbecher erst recht.
- Rutscht ein Gegenstand im Griff ab und steht wieder zwischen den Backen auf dem Tisch, merkt der Treiber das nicht. Er erkennt einen Verlust nur daran, dass die Finger 3 mm weiter zugehen.
- Der Greifer-Treiber läuft nach der Wanduhr, auch im Gleichtakt. Rechnet die Simulation langsamer als Echtzeit, schließt der Greifer für ihn langsamer.
- Kamerabilder kommen nicht aus MuJoCo. Die Kamera-Attrappen bleiben.
