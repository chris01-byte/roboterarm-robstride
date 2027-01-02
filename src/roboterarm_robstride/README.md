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
| `roboterarm_robstride/waechter.py` | Kern des Wächters: Kein Aussetzer lässt den Arm los, Freigabebefehle nur während einer Freigabe durch eine Person, glaubwürdige Winkel und Momentgrenzen vor jeder Freigabe, Sollwerte ohne Moment ab der Freigabe, bis der Bahnregler läuft. Ohne ROS. |
| `roboterarm_robstride/absenken.py` | Den gehobenen Arm langsam nach unten führen, ohne Treiber und Bahnplanung. Ohne ROS. |
| `roboterarm_robstride/akku.py` | Ab welcher Spannung der Akku leer wird und der Arm sich ablegt. Ohne ROS. |
| `roboterarm_robstride/stellung.py` | Wo der Arm steht, solange der Treiber es nicht sagt: welchen Winkeln der Wächter glaubt und wann er schweigt. Ohne ROS. |
| `roboterarm_robstride/frei.py` | Auf welchem Weg hat der Arm rundherum Luft? Nur dort meldet ihn der Wächter als frei, für die Stromplatine ([Vertrag](../../contracts/frei.md)). Ohne ROS. |
| `roboterarm_robstride/waechter_node.py` | Der Wächter als ROS-Knoten `arm_waechter` zwischen Treiber und Bus, Dienst `arm/freigeben`, Meldungen `arm/frei` und `arm/spannung`, und `joint_states`, solange die Hardware nicht aktiv ist. |
| `roboterarm_robstride/netz.py` | Setzt dieses Profil und findet Programme des Arms, die trotzdem aus dem Heimnetz erreichbar sind. Ohne ROS. |
| `test/test_protocol.py` | 51 Prüfungen, ohne ROS und ohne Hardware. |
| `test/test_waechter.py` | 49 Prüfungen des Wächters. Acht davon brauchen ROS. Ob der Arm dabei oben bleibt, prüft `test_halten.py` in [`roboterarm_sim`](../roboterarm_sim/README.md). |
| `test/test_akku.py` | 35 Prüfungen, ab wann der Akku als leer gilt und was der Wächter dann tut. Neun davon brauchen ROS. Den ganzen Ablauf prüft `ablauf_halten.py akku` in [`roboterarm_bringup`](../roboterarm_bringup/README.md). |
| `test/test_stellung.py` | 16 Prüfungen, dass `joint_states` stimmt oder schweigt. Sechs davon brauchen ROS. `test/bus_mit_motoren.py` stellt dafür und für den Akku einen Bus mit sechs Motoren, die nur antworten. |
| `test/test_frei.py` | 38 Prüfungen, wann der Arm frei ist, eine davon mit ROS. Am Armmodell mit Schwerkraft prüft es `test_frei_am_arm.py` in [`roboterarm_sim`](../roboterarm_sim/README.md). |
| `test/test_netz.py` | 36 Prüfungen der Netzwerksperre. Drei davon brauchen ROS und prüfen, ob es dem Profil gehorcht. |

## Das Lesewerkzeug

Es fragt jeden Motor 30-mal je Sekunde nach Winkel und Drehzahl und veröffentlicht `joint_states`. Damit lässt sich der Arm am Bildschirm ansehen, während er stromlos hängt oder von Hand bewegt wird.

```bash
ros2 run roboterarm_robstride lesen
```

Es sendet nur Lesefragen. Jede ausgehende Nachricht läuft durch eine einzige Sperre, die alles außer „Kennung lesen“ und „Wert lesen“ ablehnt. Ein Test prüft alle 32 Nachrichtenarten gegen diese Sperre. Ein zweiter Test lässt das Werkzeug gegen die Attrappe laufen und zählt dort, was ankommt.

Lesewerkzeug und Treiber laufen nie zugleich, weil sonst zwei Quellen `joint_states` schreiben. Läuft der Wächter, braucht es das Lesewerkzeug nicht: Solange der Arm aus ist, meldet er die Winkel selbst.

## Der Wächter (A4)

`arm_waechter` steht zwischen Treiber und Bus. Ohne ihn erreicht kein Rahmen des Treibers die Motoren. Er sorgt für zwei Dinge:

- **Der Arm fällt nur ohne Strom.** Der Treiber `robstride_ros2` schaltet bei jedem Fehler alle Motoren ab. Hält ein Motor den Arm, lässt der Wächter das nicht durch und hält selbst weiter, bis eine Person neu freigibt oder ihn absenken lässt. Fällt auch der Wächter aus, halten die Motoren von selbst ([`docs/fallsicherheit.md`](../../docs/fallsicherheit.md)).
- **Nur eine Person gibt frei.** Der Treiber gibt einen Motor, der im Betrieb Run verlässt, von selbst wieder frei; abschalten lässt sich das nicht. Freigabebefehle gehen deshalb nur durch, während eine Person über `arm/freigeben` die Hardware freigibt.

**Die Startdatei des Roboters muss ihm sagen, wann der Akku leer ist:** `akku_warnung_v` und `akku_ablegen_v`, in V an den Motoren, am Netzteil beide 0. Ohne sie gibt er nicht frei. `sim.launch.py` nimmt 35 und 33 V wie für den HomeMY. Er fragt die Motoren mit der Nummer des Treibers. Ob ein echter Motor seine Rückmeldungen nach einer Frage mit anderer Nummer noch an den Treiber schickt, ist nämlich nicht geprüft.

Er reicht die Rahmen in einem eigenen Thread mit eigenem Executor weiter, mit Echtzeit-Vorrang 50 (Parameter `vorrang`). Ein erster Entwurf mit einem gemeinsamen Mehrthread-Executor kam bei 600 Rahmen je Sekunde nicht nach und verzögerte sie um 250 ms. Jetzt: Median 2 bis 3 ms; in der schweren Greifsimulation meist 4 bis 7 ms, höchstens 45 ms. Sein Zustand meldet dazu `alter_ms`. Befund und Prüfung: [`docs/treiber.md`](../../docs/treiber.md).

## Die Brücke zum USB-Board

`usb_bruecke` verbindet `to_can_bus` und `from_can_bus` mit dem USB-Board von RobStride. Damit erreichen Lesewerkzeug und Treiber die echten Motoren ohne weiteren Adapter.

```bash
ros2 launch roboterarm_bringup lesen.launch.py sim:=false
```

Das liest die Motoren und gibt nichts frei. Es braucht `pyserial` (Ubuntu: `python3-serial`, pixi: `pyserial`). Eine Startdatei, die echte Motoren freigibt, gibt es noch nicht; sie kommt mit der ersten Achse (A5).

- **Nur lesen ist die Vorgabe.** Ohne `nur_lesen:=false` lässt die Brücke nur „Kennung lesen“ und „Wert lesen“ durch, egal, welches Programm etwas anderes schickt.
- **Eine Simulation nebenher erreicht die Motoren nicht.** Schreibt außer dem Wächter und der Brücke noch ein Programm an den Bus, geht nichts mehr zu den Motoren, bis es beendet ist. Die Brücke nennt es. Mitlesen mit `ros2 topic echo` oder `ros2 bag record` stört nicht.
- **Höchstens zwei Nachrichten am Stück, dann wartet sie auf die Antworten.** Das Board verliert, was ankommt, während es eine Antwort weitergibt, und kann aus den Resten eine falsche Nachricht bauen ([Messung](../../docs/motormessung.md)). Auf einen Motor, der zuletzt schwieg, wartet sie nur 2 ms, sonst höchstens 10 ms.
- **Nichts kommt verspätet an.** Hält das Board nicht mit, ersetzt der neue Sollwert den wartenden für denselben Motor. Ein Halt löscht ihn und geht vor.
- **USB-Kabel ab:** Die Motoren halten von selbst ihre Stellung. Steckt es wieder, verbindet sich die Brücke von selbst, und nach höchstens 5 s geht es ohne Person weiter. Dauert es länger, gibt eine Person neu frei; der Arm bleibt dabei oben.
- **Nach einer Lücke springt kein Motor.** Die Brücke weiß, welchen Sollwert ein Motor zuletzt bestätigt hat, und führt ihn von dort mit höchstens 0,8 rad/s am Gelenk an den neuen heran. Im Betrieb liegt die Bahn darunter.

Das Thema `arm/usb_bruecke` zeigt jede halbe Sekunde, ob das Board verbunden ist, was gesendet, verworfen und ersetzt wurde und wie lange ein Motor bis zur Antwort braucht.

In der Simulation läuft mit `board:=true` alles über die Brücke und ein nachgebildetes Board. Es braucht für jeden Rahmen so lange wie die echte Leitung und verliert dieselben Nachrichten wie das echte Board. `ablauf_sim.py`, `ablauf_planung.py` und `ablauf_halten.py` bestehen damit vollständig (24.12.2026), und im gewöhnlichen Betrieb verliert das Board dabei keine Nachricht.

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

- Am echten RS02 sind Protokoll, Winkel, Schreibbefehl, Freigabe und Sollwert geprüft, einzeln am Tisch mit höchstens 1 Nm ([Messung](../../docs/motormessung.md)). Der Treiber `robstride_ros2` und ein ganzer Arm noch nicht.
- Die Brücke hat am echten Board mit einem Motor und der Last von sechs 4 von 12 000 Fragen verloren (25.12.2026, Mac). Dort dauerte ein Takt in gut 1 % der Fälle länger als 10 ms. Am Rechner des Arms misst es der [Tischtest](../../tools/tischtest/README.md) mit `--last`.
- Meldet sich ein Motor ungefragt, etwa mit einem Fehler, während der Rechner sendet, kann das Board trotz der Brücke eine Nachricht verlieren.
- Für zwölf Motoren reicht das Board nicht: Mit dem Warten auf die Antworten passen sechs in einen Takt von 10 ms.
- Ob das Board den Rechner galvanisch vom Motorkreis trennt, sagt der Hersteller nicht. Für den fertigen Roboter ist deshalb ein getrennter SocketCAN-Adapter vorgesehen. Das fertige Paket `ros2_socketcan` kennt weder „nur lesen“ noch die Sperre gegen eine Simulation nebenher. Deshalb bekommt dann besser diese Brücke einen zweiten Anschluss.

## Der Adapter für den fertigen Roboter

Empfohlen ist der DSD TECH SH-C30G, einer je Roboter, etwa 26 € (Stand 23.12.2026, noch nicht bestätigt und nicht ausprobiert). Er trennt den Rechner vom Motorkreis und kann senden und empfangen zugleich, was das USB-Board nicht kann. Für zwei Arme an einem Bus ist ein solcher Adapter nötig. Ob er zuverlässiger ist als das Board, entscheidet eine Abnahme am Tisch, bevor er eingebaut wird ([`docs/fallsicherheit.md`](../../docs/fallsicherheit.md)). Nach Angaben des Herstellers:

- Signal und Versorgung der CAN-Seite sind vom USB getrennt. Bis zu welcher Spannung, steht dort nicht.
- Klassisches CAN bis 1 Mbit/s, wie es die Motoren brauchen.
- Firmware candleLight ab Werk: Unter Linux erscheint er ohne Installation als `can0`.
- Schraubklemmen für CAN_L, CAN_H, getrennte Masse und getrennte 5 V, dazu ein Schalter für den Abschlusswiderstand von 120 Ω.

Seine Masse gehört an Minus der Motorversorgung und nie an die Masse des Rechners, sonst ist die Trennung aufgehoben. Günstiger ist der MKS CANable Pro mit Trennung (rund 21 €). Er braucht für `can0` womöglich erst die Firmware candleLight.
