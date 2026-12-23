# roboterarm_robstride

Die RobStride-Motoren des Arms am CAN-Bus: das Protokoll, die Zuordnung von Gelenk zu Motor und ein Lesewerkzeug, das keinen Motor freigibt.

## Inhalt

| Pfad | Inhalt |
| --- | --- |
| `config/motoren.yaml` | Je Gelenk: CAN-Nummer, Motortyp, Übersetzung, Drehrichtung, Grenzen, Reglerwerte, Momentgrenze im Motor. Eine Quelle für Treiber, Lesewerkzeug, Wächter und Attrappe. |
| `config/nur_dieser_rechner.xml` | Profil für Fast DDS: Die Programme des Arms hören nur auf dem eigenen Rechner ([`docs/netzwerk.md`](../../docs/netzwerk.md)). |
| `roboterarm_robstride/protocol.py` | Nachrichten des RobStride-Protokolls bauen und lesen. Ohne ROS. |
| `roboterarm_robstride/joints.py` | Umrechnung zwischen Gelenk und Motor, wie im Treiber `robstride_ros2`. |
| `roboterarm_robstride/reader.py` | Kern des Lesewerkzeugs. Ohne ROS. |
| `roboterarm_robstride/reader_node.py` | Das Lesewerkzeug als ROS-Knoten `lesen`. |
| `roboterarm_robstride/usb_board.py` | Format des RobStride-USB-Boards am seriellen Anschluss. Ohne ROS. Benutzt von der Brücke, vom [Tischtest](../../tools/tischtest/README.md) und vom [Einrichtprogramm](../../tools/einrichten/README.md). |
| `roboterarm_robstride/anschluss.py` | Serieller Anschluss über pyserial und die Suche nach dem richtigen Adapter. Ohne ROS. |
| `roboterarm_robstride/bruecke.py` | Kern der Brücke zum USB-Board. Ohne ROS. |
| `roboterarm_robstride/bruecke_node.py` | Die Brücke als ROS-Knoten `usb_bruecke`. |
| `roboterarm_robstride/waechter.py` | Kern des Wächters: Freigabebefehle nur während einer Freigabe durch eine Person, glaubwürdige Winkel und Momentgrenzen vor jeder Freigabe, Sollwerte ohne Moment ab der Freigabe, bis der Bahnregler läuft. Ohne ROS. |
| `roboterarm_robstride/waechter_node.py` | Der Wächter als ROS-Knoten `arm_waechter` zwischen Treiber und Bus, Dienst `arm/freigeben`. |
| `roboterarm_robstride/netz.py` | Setzt dieses Profil und findet Programme des Arms, die trotzdem aus dem Heimnetz erreichbar sind. Ohne ROS. |
| `test/test_protocol.py` | 46 Prüfungen, ohne ROS und ohne Hardware. |
| `test/test_waechter.py` | 35 Prüfungen des Wächters. Sieben davon brauchen ROS. |
| `test/test_netz.py` | 28 Prüfungen der Netzwerksperre. Drei davon brauchen ROS und prüfen, ob es dem Profil gehorcht. |

## Das Lesewerkzeug

Es fragt jeden Motor 30-mal je Sekunde nach Winkel und Drehzahl und veröffentlicht `joint_states`. Damit lässt sich der Arm am Bildschirm ansehen, während er stromlos hängt oder von Hand bewegt wird.

```bash
ros2 run roboterarm_robstride lesen
```

Es sendet nur Lesefragen. Jede ausgehende Nachricht läuft durch eine einzige Sperre, die alles außer „Kennung lesen“ und „Wert lesen“ ablehnt. Ein Test prüft alle 32 Nachrichtenarten gegen diese Sperre. Ein zweiter Test lässt das Werkzeug gegen die Attrappe laufen und zählt dort, was ankommt.

Lesewerkzeug und Treiber laufen nie zugleich, weil sonst zwei Quellen `joint_states` schreiben.

## Der Wächter (A4)

Der Treiber `robstride_ros2` gibt einen Motor, der im Betrieb Run verlässt, von selbst wieder frei; abschalten lässt sich das nicht. Der Wächter steht deshalb zwischen Treiber und Bus. Er reicht jeden Rahmen weiter, nur Freigabebefehle (Typ 3) nicht: Die gehen nur durch, während eine Person über `arm/freigeben` die Hardware freigibt. Kommt einer außerhalb, sperrt er ihn und schickt allen Motoren Halt. Ohne ihn erreicht kein Rahmen des Treibers den Bus.

Er reicht die Rahmen in einem eigenen Thread mit eigenem Executor weiter, mit Echtzeit-Vorrang 50 (Parameter `vorrang`), und prüft nur die Kennung. Ein erster Entwurf mit einem gemeinsamen Mehrthread-Executor kam bei 600 Rahmen je Sekunde nicht nach: 250 ms Verzug, die Motoren fielen über ihre Überwachung aus Run. Jetzt: Median 2 bis 3 ms; in der schweren Greifsimulation meist 4 bis 7 ms, höchstens 45 ms. Sein Zustand meldet dazu `alter_ms`. Befund und Prüfung: [`docs/treiber.md`](../../docs/treiber.md).

## Die Brücke zum USB-Board

`usb_bruecke` verbindet `to_can_bus` und `from_can_bus` mit dem USB-Board von RobStride. Damit erreichen Lesewerkzeug und Treiber die echten Motoren ohne weiteren Adapter.

```bash
ros2 launch roboterarm_bringup lesen.launch.py sim:=false
```

Das liest die Motoren und gibt nichts frei. Es braucht `pyserial` (Ubuntu: `python3-serial`, pixi: `pyserial`). Eine Startdatei, die echte Motoren freigibt, gibt es noch nicht; sie kommt mit der ersten Achse (A5).

- **Nur lesen ist die Vorgabe.** Ohne `nur_lesen:=false` lässt die Brücke nur „Kennung lesen“ und „Wert lesen“ durch, egal, welches Programm etwas anderes schickt.
- **Eine Simulation nebenher erreicht die Motoren nicht.** Schreibt außer dem Wächter und der Brücke noch ein Programm an den Bus, geht nichts mehr zu den Motoren, bis es beendet ist. Die Brücke nennt es. Mitlesen mit `ros2 topic echo` oder `ros2 bag record` stört nicht.
- **Nichts kommt verspätet an.** Hält das Board nicht mit, fallen Sollwerte weg, statt sich zu stauen. Der nächste kommt nach 10 ms.
- **USB-Kabel ab:** Die Motoren schalten sich nach 0,2 s ab, der Arm fällt in die Hängestellung. Steckt es wieder, verbindet sich die Brücke von selbst. Freigeben muss danach eine Person.

Das Thema `arm/usb_bruecke` zeigt jede halbe Sekunde, ob das Board verbunden ist, was gesendet und verworfen wurde und wie lange ein Motor bis zur Antwort braucht.

In der Simulation läuft mit `board:=true` alles über die Brücke und ein nachgebildetes Board, das jeden Rahmen so lange aufhält wie die echte Leitung. `ablauf_sim.py` besteht damit vollständig, im Gleichtakt, nach der Wanduhr und mit MuJoCo, `ablauf_planung.py` ebenso (23.12.2026). Bis „Bereit“ gingen je Lauf rund 9300 Rahmen ans Board, keiner fiel weg. Ein Motor antwortet dort im Median nach 3 bis 5 ms, in der gemessenen Sekunde höchstens nach 11 ms.

| Problem | Abhilfe |
| --- | --- |
| Kein Zugriff auf `/dev/ttyUSB0` | `sudo usermod -aG dialout $USER`, dann ab- und wieder anmelden |
| Board nicht gefunden, obwohl es steckt | Unter Ubuntu nimmt sich manchmal `brltty` den Chip, ein Programm für Braillezeilen. Wer keine benutzt: `sudo apt remove brltty`, dann das Board neu einstecken |
| Mehrere Adapter mit demselben Chip | `geraet:=/dev/ttyUSB1` angeben |

## Vorläufige Werte in `motoren.yaml`

| Wert | Warum vorläufig | Wird festgelegt in |
| --- | --- | --- |
| `can_id` 1 bis 6 | Die Motoren kommen ab Werk alle mit derselben Nummer. | A2 |
| `direction` überall 1 | Die Drehrichtung jedes Motors zeigt erst der Versuch. | A5 |
| `kp`, `kd` | Nur in der Simulation erprobt. | A5 |
| `velocity` 0,5 rad/s | Bewusst niedrig. | A5 |
| `hang_tol_deg` 15 an J2 und J4 | Wie weit neben null die Reibung den stromlosen Arm festhält, ist nur in der Simulation gerechnet (8°). | A5 |

## Quellen

- Handbücher RS02 und RS00 von RobStride, Kapitel 4.
- Gegenprobe gegen `robstride_ros2` 0.3.0 (MIT): Dessen Treiber spricht in der Simulation fehlerfrei mit der Attrappe, die dieses Protokoll-Modul benutzt.

## Bekannte Grenzen

- Am echten Motor ist noch nichts geprüft. Das folgt mit A2, zuerst einzeln mit dem [Tischtest](../../tools/tischtest/README.md).
- Ob ein Motor in Reset auf Lesefragen antwortet, steht so im Handbuch, ist aber noch nicht gemessen.
- Die Brücke ist am echten Board noch nicht gelaufen. Ob das Board die Last von sechs Motoren ohne Aussetzer schafft, misst der [Tischtest](../../tools/tischtest/README.md) an einem Motor, nur mit Leseanfragen.
- Ob das Board den Rechner galvanisch vom Motorkreis trennt, sagt der Hersteller nicht. Für den fertigen Roboter ist deshalb ein getrennter SocketCAN-Adapter vorgesehen. Das fertige Paket `ros2_socketcan` kennt weder „nur lesen“ noch die Sperre gegen eine Simulation nebenher. Deshalb bekommt dann besser diese Brücke einen zweiten Anschluss.

## Der Adapter für den fertigen Roboter

Empfohlen ist der DSD TECH SH-C30G, einer je Roboter, etwa 26 € (Stand 23.12.2026, noch nicht bestätigt und nicht ausprobiert). Nach Angaben des Herstellers:

- Signal und Versorgung der CAN-Seite sind vom USB getrennt. Bis zu welcher Spannung, steht dort nicht.
- Klassisches CAN bis 1 Mbit/s, wie es die Motoren brauchen.
- Firmware candleLight ab Werk: Unter Linux erscheint er ohne Installation als `can0`.
- Schraubklemmen für CAN_L, CAN_H, getrennte Masse und getrennte 5 V, dazu ein Schalter für den Abschlusswiderstand von 120 Ω.

Seine Masse gehört an Minus der Motorversorgung und nie an die Masse des Rechners, sonst ist die Trennung aufgehoben. Günstiger ist der MKS CANable Pro mit Trennung (rund 21 €). Er braucht für `can0` womöglich erst die Firmware candleLight.
