# roboterarm_description

Das Armmodell für Meilenstein A3: Glieder, Achsen, Grenzen, Greifpunkt, Kameralage und Kollisionskörper. Es entsteht aus der STEP-Datei in `hardware/cad/`.

Das Paket bewegt nichts. Es öffnet keinen Bus und spricht keinen Motor an.

![Armmodell in vier Stellungen](../../docs/img/armmodell.png)

## Inhalt

| Pfad | Inhalt |
| --- | --- |
| `urdf/roboterarm.xacro` | Das Modell als Baustein für die Roboter-Repos. Erzeugte Datei. |
| `urdf/roboterarm.urdf.xacro` | Der Arm allein, zum Ansehen und Prüfen. |
| `meshes/visual/` | Sieben vereinfachte Netze, je Glied eines, zusammen 3,7 MB. |
| `config/cad_reference.json` | Die Messwerte aus der STEP-Datei, gegen die der Test prüft. |
| `config/grenzen_cad.json` | Wo sich die Glieder jedes Gelenks im CAD berühren (A3, `tools/cad/grenzen_pruefen.py`). Der Test hält die Grenzen mindestens 4° davor. |
| `launch/view.launch.py` | Anzeige in RViz mit Schiebereglern. |
| `test/test_model.py` | 31 Prüfungen, ohne ROS und ohne Hardware. |

Namen, Nullstellung, Drehrichtungen und Grenzen stehen in [`contracts/gelenke.md`](../../contracts/gelenke.md).

## Prüfen

Ohne ROS, nur mit Python:

```bash
pip install numpy pytest xacro
```

```bash
pytest src/roboterarm_description/test
```

Mit ROS 2:

```bash
colcon build --packages-select roboterarm_description
```

```bash
colcon test --packages-select roboterarm_description
```

Der Test prüft:

- Namen und Reihenfolge der Gelenke und Glieder.
- Grenzen wie im Vertrag.
- Alle sechs Achsen liegen dort, wo sie in der STEP-Datei gemessen sind, auf 0,02 mm.
- Längen, Greifpunkt, Fingerspitze und Kamera wie in der STEP-Datei.
- Nullstellung und alle sechs Drehrichtungen wie im Vertrag.
- Jedes Glied liegt ganz in seinen Kollisionskörpern.
- In sechs festen Haltungen berühren sich nicht benachbarte Glieder nicht.

## Ansehen in RViz

```bash
ros2 launch roboterarm_description view.launch.py
```

In RViz als „Fixed Frame“ `arm_base_link` wählen und die Anzeige „RobotModel“ mit dem Thema `/robot_description` hinzufügen. Die Schieberegler bewegen nur das Bild.

## In einen Roboter einbinden

```xml
<xacro:include filename="$(find roboterarm_description)/urdf/roboterarm.xacro"/>
<xacro:roboterarm prefix="arm_"/>
<joint name="arm_mount" type="fixed">
  <parent link="..."/>
  <child link="arm_base_link"/>
  <origin xyz="..." rpy="..."/>
</joint>
```

Die Anbaulage gehört ins Roboter-Repo.

## Kollisionskörper

Jedes Glied hat zwei bis vier einfache Körper: Zylinder um die Motoren, Quader um Halter und Rohr. Sie sind aus den Teilen der STEP-Datei berechnet und 1 mm größer als das Teil.

Der Greifer ist für die volle Öffnung von 85 mm umhüllt. Die Fingerhülle ist deshalb 140 mm breit und reicht 10,5 mm über die gezeichneten Fingerspitzen hinaus.

## Vorläufige Werte

| Wert | Im Modell | Herkunft |
| --- | --- | --- |
| Geschwindigkeit je Gelenk | 0,5 rad/s | Bewusst niedrig gewählt. Kein Messwert. |
| Moment J1, J3, J4 | 6 Nm | Dauermoment RS02 laut Armprüfung |
| Moment J2 | 30 Nm | 6 Nm mal 5, ohne Verluste im Getriebe |
| Moment J5, J6 | 3,6 Nm | Dauermoment RS00 laut Armprüfung |

Die Momente im Modell sind die Dauermomente. Was ein Motor höchstens gibt, begrenzt seit A4 die Momentgrenze im Motor, die der Wächter vor jeder Freigabe schreibt: J1 3, J2 4 (am Gelenk 20), J3 und J4 je 6, J5 und J6 je 3 Nm, siehe `roboterarm_robstride/config/motoren.yaml`. Geschwindigkeit und Haltemomente misst A5 am Arm nach.

## Bekannte Grenzen

- Das Modell hat keine Massen. Für Bahnplanung und Anzeige reicht das, für eine Physik-Simulation nicht.
- Die Finger sind fest in halb offener Stellung gezeichnet, Spalt 42,5 mm. Die Öffnung meldet der Greifer-Treiber auf `greifer/zustand`. Bewegliche Finger im Modell fehlen noch.
- Die Kameralage ist der Wert aus dem CAD. Die echte Lage liefert die Kalibrierung.
- Kabel, Stecker und Schraubenköpfe sind nicht in den Kollisionskörpern.
- Roboterkörper, Tisch und Anbaulage fehlen. Sie kommen aus dem Roboter-Repo und mit A9.
- Die Abnahme von A3 steht noch aus: Der von Hand bewegte Arm muss sich am Bildschirm mit dem echten decken. Dafür braucht es den gebauten Arm und den Lesetreiber.

## Neu erzeugen

Nach einer neuen STEP-Datei: siehe [`tools/cad/README.md`](../../tools/cad/README.md). `urdf/roboterarm.xacro` und die Netze nicht von Hand ändern.

## Rückfallweg

Noch nutzt kein anderes Paket dieses Modell. Der Commit lässt sich ohne Folgen zurücknehmen.
