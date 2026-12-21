# roboterarm_mujoco

MuJoCo als zweite, freiwillige Physik der Simulation. Treiber, Wächter, CAN-Protokoll, Regler und MoveIt bleiben, wie sie sind. MuJoCo rechnet nur, was hinter den simulierten Motoren passiert: die gekoppelte Bewegung aller Glieder mit Reibung, Rotorträgheit und Anschlägen.

Auftrag und Stufen: [`docs/mujoco_konzept.md`](../../docs/mujoco_konzept.md). Ergebnisse: [`docs/mujoco_bericht.md`](../../docs/mujoco_bericht.md).

Es ist kein echter Bus und kein echter Motor beteiligt.

## Start

```bash
ros2 launch roboterarm_bringup sim.launch.py physik:=mujoco
```

Vorgabe bleibt `physik:=attrappe`. Die `*_sim.launch.py` reichen `physik` durch. Mit `physik:=mujoco` startet statt `attrappe` das Programm `attrappe_mujoco`: derselbe Knoten `roboterarm_attrappe` mit denselben Themen und Diensten unter `sim/`. Fehlt MuJoCo, bricht er mit Meldung ab und fällt nie still auf die Attrappe zurück.

## Ansicht

```bash
ros2 launch roboterarm_bringup sim.launch.py physik:=mujoco ansicht:=true
```

Öffnet den passiven Viewer von MuJoCo und zeigt den Arm so, wie ihn die Physik gerade rechnet, mit den Netzen aus der CAD. Oben links stehen Strom, Bus, Motoren in Run, Nutzlast und Zeit. Eine orange Kugel am Greifpunkt zeigt die Nutzlast von `sim/nutzlast`. Sie hat keine Masse und keinen Kontakt.

- Maus: links ziehen dreht, rechts ziehen verschiebt, Rad zoomt.
- Doppelklick wählt ein Glied. Strg und rechts ziehen stößt es an, der Regler hält dagegen, wenn der Arm freigegeben ist.
- Das Fenster braucht einen Bildschirm. Es ist nur zum Ansehen und nie für Prüfungen, denn das Zeichnen kostet Rechenzeit neben der zeitkritischen Simulation.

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
| `bus_node.py`, `attrappe_mujoco.py` | `MujocoBusNode(FakeBusNode)` mit `ARM = MujocoArm` und das Programm dazu |
| `traegheit.py` | rechnet die angenommenen Trägheitstensoren aus den Kollisionskörpern |
| `config/mujoco.yaml` | nur neue Werte, jeder mit dem Vermerk „gemessen“ oder „Annahme“ |

## Eine Quelle je Wert

| Wert | Quelle |
| --- | --- |
| Glieder, Achsen, Kollisionskörper, Netze, Greifpunkt | URDF |
| Massen, Schwerpunkte, Reibung, Rotorträgheit, Anschlagsabstand, Takt, Schwerkraft | `roboterarm_sim/config/sim.yaml` |
| Grenzen, Übersetzungen | `roboterarm_robstride/config/motoren.yaml` |
| Trägheitstensoren, Härte von Anschlag und Haftreibung | `config/mujoco.yaml` |
| MIT-Gesetz, Betriebsarten, Überwachung, Momentgrenze | `FakeMotor` in `roboterarm_sim` |

MuJoCo bekommt das fertige Gelenkmoment aus `FakeMotor.drive_torque()` über `qfrc_applied`. Ein eigenes Regelgesetz gibt es hier nicht.

## Modell

- Die Welt von MuJoCo ist der Rahmen `arm_base_link`. Der Fuß von J1 liegt im Ursprung.
- Gelenke: Armatur = Rotorträgheit · i², Dämpfung = viskose Reibung · i², Haftreibung = Coulomb · i, beim Zusatzgetriebe von J2 plus `gearbox_coulomb`. i ist die Übersetzung. Bereich = Vertragsgrenze ± 5°.
- Anschläge und Haftreibung sind so hart, wie es der Zeitschritt von 1 ms erlaubt. Mit den Vorgaben von MuJoCo kroch J6 in der Hängestellung 2° in 10 s, und J4 ging 0,4° über den Anschlag.
- Kontakt rechnen nur die Quader und Zylinder des URDF. Die Netze sind nur zum Ansehen.
- Ausgeschlossen ist nur das Paar Fuß und `arm_link1`, mit Grund in `modell.py`. Nicht ausgeschlossen sind:
  - Fuß und `arm_link2` ab J2 104,6°. MoveIt prüft dieses Paar auch.
  - Die Hand gegen Fuß, `arm_link1`, `arm_link2` oder `arm_link3`. Das sind echte Selbstkollisionen.
- Die Nutzlast von `sim/nutzlast` ist eine Punktmasse am Greifpunkt aus dem URDF.

## Prüfungen

Im Hauptordner mit `pytest` oder mit `colcon test`. Ohne MuJoCo werden sie übersprungen, bis auf die Prüfung, dass das Programm ohne MuJoCo abbricht.

| Datei | Prüft |
| --- | --- |
| `test_modell.py` | T1 Lagen der Glieder, T2 Haltemomente mit und ohne Nutzlast, Werte aus ihren Quellen, Netze, Ausschlüsse, feste Haltungen ohne Eigenkontakt, kein MuJoCo im Standardweg |
| `test_attrappe_mit_mujoco.py` | T3: die Prüfungen von `test_sim.py` unverändert mit beiden Physiken |
| `test_ruhe_und_fall.py` | T4 Halten in Bereit und Fall ohne Strom, Ersatz für die eine Prüfung der Attrappe, die mit MuJoCo nicht gilt, lange gleich kurze Schritte |
| `test_programm.py` | Abbruch ohne MuJoCo, Haken in `fake_bus_node.py` |

## Grenzen

- Die Trägheitstensoren sind Annahmen. Gemessen ist keine Trägheit.
- Greifer, Tisch und Gegenstände kommen erst mit M2. Bis dahin hält die Greifer-Attrappe die Gegenstände nach ihren Regeln und meldet die Nutzlast.
- Kamerabilder kommen nicht aus MuJoCo. Die Kamera-Attrappen bleiben.
