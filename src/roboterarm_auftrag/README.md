# roboterarm_auftrag

Der Arm nimmt Aufträge an: holen, abstellen, Haltung einnehmen. Was darin steht und was zurückkommt, regelt [`contracts/auftrag.md`](../../contracts/auftrag.md). Die Nachrichten liegen in [`roboterarm_interfaces`](../roboterarm_interfaces), einem Paket ohne MoveIt und Treiber.

| Datei | Inhalt | ROS |
| --- | --- | --- |
| `ausgang.py` | alle Gründe, was der Roboter danach tun soll, und der Satz für die Person | nein |
| `annahme.py` | die drei Aktionen und `arm/auftrag`: ein Auftrag nach dem anderen, jederzeit abbrechbar | ja |
| `attrappe.py` | Attrappe des Arms: nimmt dieselben Aufträge an, die Gelenke fahren mit | ja |

## Attrappe

```bash
ros2 run roboterarm_auftrag attrappe --ros-args -r __ns:=/arm_rechts -p tempo:=10.0
```

Sie braucht kein MoveIt, keine Kamera und keine Motoren und ist für viele schnelle Läufe des Roboterprogramms da. Sie sieht nichts und prüft nichts: Jeder Auftrag gelingt, solange man ihr nichts anderes ansagt. Mit `tempo` 1 dauert Holen so lange wie gerechnet.

Einen Fehler sagt man ihr für den nächsten Auftrag an, mit einem Grund aus dem Vertrag:

```bash
ros2 topic pub --once /arm_rechts/sim/ausgang std_msgs/msg/String "{data: zugestellt}"
```

Die Haltungen stammen aus einem gerechneten Griff an einem Tisch von 0,75 m und einem Abstellen aus 42 cm vor der Kante. Annahme und Gründe sind dieselben Dateien wie beim wirklichen Arm.

Prüfungen: `test/test_attrappe.py`, 15 Fälle über die Aktionen, auch Abbruch mitten in der Fahrt und zwei Aufträge zugleich. Sie brauchen ROS.
