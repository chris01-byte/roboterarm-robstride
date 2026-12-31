# roboterarm_auftrag

Der Arm nimmt Aufträge an: holen, abstellen, Haltung einnehmen. Was darin steht und was zurückkommt, regelt [`contracts/auftrag.md`](../../contracts/auftrag.md). Die Nachrichten liegen in [`roboterarm_interfaces`](../roboterarm_interfaces), einem Paket ohne MoveIt und Treiber.

| Datei | Inhalt | ROS |
| --- | --- | --- |
| `ausgang.py` | alle Gründe, was der Roboter danach tun soll, und der Satz für die Person | nein |
| `annahme.py` | die drei Aktionen und `arm/auftrag`: ein Auftrag nach dem anderen, jederzeit abbrechbar | ja |
| `arbeit.py` | der Ablauf: umsehen, greifen, wiegen, tragen, abstellen, Haltung, und wie der Arm nach einem Fehler oder Abbruch wieder herausfindet | ja |
| `stelle.py` | wo eine Stelle aus einem Auftrag vom Roboter aus liegt, für Arm und Attrappe gleich | ja |
| `greifer.py` | redet mit dem Greifer-Treiber: öffnen, greifen, hält er noch? War die Verbindung zum Servo dabei kurz weg, versucht er es noch einmal | ja |
| `gedaechtnis.py` | was der Greifer hält, über einen Neustart hinweg | nein |
| `arm.py` | der Knoten für den wirklichen Arm und die Simulation | ja |
| `attrappe.py` | Attrappe des Arms: nimmt dieselben Aufträge an, die Gelenke fahren mit | ja |

## Der Arm

```bash
ros2 run roboterarm_auftrag arm
```

Er braucht MoveIt, den Wächter, den Bahnregler, den Greifer, das Tiefenbild der Handkamera und die gemessene Fläche des Roboters. In der Simulation startet alles zusammen mit [`auftrag_sim.launch.py`](../roboterarm_bringup/README.md#aufträge-in-der-simulation). Er gibt nichts frei: Ohne eine Person, die Arm und Greifer freigegeben hat, lehnt er jeden Auftrag ab.

Nach jedem Schritt weiß er, wie er steht und was er hält. Deshalb findet er auch nach einem Abbruch an beliebiger Stelle wieder heraus:

| So steht er | `arm/haltung` bringt ihn |
| --- | --- |
| mit leerer Hand irgendwo über der Fläche | in die Ruhe |
| die Finger um einen Gegenstand, der noch steht | erst gerade zurück, dann in die Ruhe |
| mit dem Gegenstand am Tisch | so hin, dass der Roboter gerade wegfahren darf (`zu_nah`), danach in die Fahrhaltung |
| mit dem Gegenstand beim Suchen nach einem Platz | auf dem Weg zurück, auf dem er kam |

Ein Fehler in einem Programmteil beendet nur den Auftrag, mit `stoerung`. Der Knoten läuft weiter.

Was der Greifer hält, steht in einer kleinen Datei unter `~/.local/state/roboterarm`, vom Schließen der Finger bis zum Loslassen (Parameter `gehalten_datei`, leer schaltet sie ab). Nach einem Absturz liest der Knoten sie und fragt den Greifer, ob er wirklich noch etwas hält. Hält der Greifer etwas, wozu es keine Datei gibt, meldet der Arm `hand_voll`, und eine Person muss nachsehen.

## Attrappe

```bash
ros2 run roboterarm_auftrag attrappe --ros-args -r __ns:=/arm_rechts -p tempo:=10.0
```

Sie braucht kein MoveIt, keine Kamera und keine Motoren und ist für viele schnelle Läufe des Roboterprogramms da. Sie sieht nichts und prüft nichts: Jeder Auftrag gelingt, solange man ihr nichts anderes ansagt. Mit `tempo` 1 dauert ein Auftrag etwa so lange wie beim wirklichen Arm in der Simulation: Holen 2, Abstellen 2 bis 3 Minuten.

Einen Fehler sagt man ihr für den nächsten Auftrag an, mit einem Grund aus dem Vertrag:

```bash
ros2 topic pub --once /arm_rechts/sim/ausgang std_msgs/msg/String "{data: zugestellt}"
```

Die Haltungen stammen aus einem gerechneten Griff an einem Tisch von 0,75 m, 28 cm vor der Kante, und einem Abstellen aus 39 bis 44 cm. Auf keinem ihrer Wege stößt sie dort an Tisch oder Roboter. Annahme und Gründe sind dieselben Dateien wie beim wirklichen Arm.

## Prüfungen

- `test/test_attrappe.py`: 19 Fälle über die Aktionen und die Wege der Attrappe, auch Abbruch mitten in der Fahrt und zwei Aufträge zugleich.
- `test/test_arbeit.py`: 48 Fälle, was der Arm annimmt, ablehnt und nach einem Fehler oder Neustart tut, ohne MoveIt, Kamera und Greifer.
- `test/test_greifer.py`: 14 Fälle, was er vom Greifer weiß und mit ihm macht.
- Der ganze Ablauf in der Simulation: [`ablauf_auftrag.py`](../roboterarm_bringup/README.md#ablaufprüfungen).

Alle brauchen ROS.
