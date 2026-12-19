# roboterarm_greifer

Treiber für den 85-mm-Greifer mit DYNAMIXEL XL330-M077-T, Meilenstein A7 des Masterplans. Dazu eine Attrappe des Servos für die Simulation.

Stand: in der Simulation geprüft. Am echten Greifer ist noch nichts gelesen oder bewegt.

Konstruktion des Greifers: HomeMy-Repo, Branch `claude/robotergreifer`, `hardware/gripper/85mm-xl330`, Stand `1aedb9a`. Die Maße für Kinematik und Kraft sind von dort übernommen, die Rechnung ist hier neu geschrieben.

## Inhalt

| Pfad | Inhalt |
| --- | --- |
| `config/greifer.yaml` | Servo, Referenzfahrt, Fahren, Greifen, Annahmen der Attrappe |
| `roboterarm_greifer/kinematik.py` | Öffnung, Spindel und Servo-Umdrehungen, Wandern der Pads, Kraft aus Strom |
| `roboterarm_greifer/xl330.py` | Steuertabelle des Servos, Protocol 2.0 für die Attrappe |
| `roboterarm_greifer/treiber.py` | Der Treiber über `dynamixel_sdk`, ohne ROS |
| `roboterarm_greifer/greifer_node.py` | Knoten `greifer`: Dienste, Aktion, Zustand |
| `roboterarm_greifer/attrappe.py` | Servo am Pseudo-Terminal, Mechanik, Gegenstände, ohne ROS |
| `roboterarm_greifer/attrappe_node.py` | Knoten `greifer_attrappe` für die Simulation |
| `test/test_greifer.py` | 19 Prüfungen: der Treiber spricht über `dynamixel_sdk` mit der Attrappe |

Schnittstellen und Regeln stehen im Vertrag [`contracts/zustaende.md`](../../contracts/zustaende.md), Abschnitt Greifer.

## Wie der Treiber arbeitet

1. **Verbinden:** Anschluss öffnen, Servo am Modell 1190 erkennen, Moment aus. Die Spindel hält, was der Greifer hat.
2. **Freigeben, nur durch eine Person:** Betriebsart „Lage mit Stromgrenze“, Stromgrenze 1,0 A ins EEPROM des Servos, Moment an, Bus-Watchdog 0,5 s.
3. **Referenzfahrt:** Mit 0,25 A gegen den Anschlag AUF, bis der Servo 0,3 s steht. Dort stehen die Finger 91 mm weit offen. Von hier zählt die Öffnung.
4. **Fahren:** Ziel aus der Öffnung über das Gestänge, auf 1 mm. Stromgrenze beim Fahren 0,4 A.
5. **Greifen:** Ziel 10 mm enger als die erwartete Breite. Die Stromgrenze ergibt die Kraft je Finger. Bleibt der Servo stehen und liegt der Strom an der Grenze, hat er gegriffen. Danach sinkt der Strom auf 0,3 A, die Spindel hält die Kraft allein.
6. **Halten prüfen:** Schließt er beim Halten um mehr als 3 mm weiter, ist der Gegenstand weg.

| Öffnung | Umdrehungen ab Anschlag AUF | Kraft je Finger bei 1,0 A | Strom für 20 N | Padmitte gegenüber halb offen |
| --- | --- | --- | --- | --- |
| 0 mm | 6,81 | 27,2 N | 0,73 A | 0,9 mm zum Handgelenk |
| 25 mm | 4,98 | 28,4 N | 0,70 A | 0,8 mm vom Handgelenk weg, tiefste Lage |
| 42,5 mm | 3,67 | 28,5 N | 0,70 A | 0, so steht der Greifer im Armmodell |
| 65 mm | 2,00 | 28,5 N | 0,70 A | 3,5 mm zum Handgelenk |
| 85 mm | 0,48 | 30,0 N | 0,67 A | 9,7 mm zum Handgelenk |
| 91 mm, Anschlag | 0 | 31,2 N | 0,64 A | 12,3 mm zum Handgelenk |

Gegen die Kennwerte der Konstruktion geprüft: 6,33 Umdrehungen und 25 921 Pulse für 0 bis 85 mm, 0,48 Umdrehungen vom Anschlag bis 85 mm, Übersetzung 0,285 bis 0,314, 27 bis 30 N bei 1,0 A, 40 bis 44 N bei 1,47 A, Hub der Fingerspitze 10,5 mm.

Die Padmitte wandert mit der Öffnung. Bei einer Dose von 65 mm liegt sie 3,5 mm näher am Handgelenk als der Greifpunkt im Armmodell. Das gehört in C3.

## Die Attrappe

Ein XL330 mit Steuertabelle an einem Pseudo-Terminal. Der echte Treiber öffnet es wie den USB-Adapter. Dahinter:

- Spindel und Gestänge aus `kinematik.py`, Anschlag AUF bei 91 mm, Pads pressen sich unter 0 mm zusammen.
- Selbsthemmung: Ein Gegenstand drückt die Finger nicht auf. Ohne Moment steht die Welle.
- Der Servo fährt, bis er das Ziel erreicht oder die Stromgrenze nicht weiter reicht.
- Nach dem Einschalten zählt der Servo die Lage neu innerhalb einer Umdrehung.
- Bus-Watchdog: Kommt länger kein Paket, bleibt der Servo stehen, bis er neu freigegeben wird.
- Gegenstände: Steht einer zwischen den Pads, schiebt der erste Finger ihn zur Mitte. Geklemmt geht er mit dem Greifer mit. Reicht die Reibung nicht für sein Gewicht, rutscht er beim Anheben heraus. Beim Öffnen bleibt er stehen, wenn er höchstens 1 cm über dem Tisch ist, sonst fällt er.

Annahmen, keine Messwerte: Steifigkeit 30 N/mm je Finger, Reibwert 0,6, Massen Dose 0,40 kg, Becher 0,25 kg, Schachtel 0,20 kg, Wirkungsgrad der Spindel 0,46.

## Prüfen

```bash
pytest src/roboterarm_greifer/test
```

Braucht `dynamixel_sdk` (`ros-jazzy-dynamixel-sdk` oder `pip install dynamixel-sdk`) und `pyserial`. Der ganze Griff mit Arm, Kamera und Greifer steht in `roboterarm_bringup`, siehe `greifen_sim.launch.py` und `test/ablauf_greifen.py`.

## Vor dem ersten echten Einsatz (A7)

- Die Adressen der Steuertabelle stimmen mit ROBOTIS' Modelldatei überein. Die Einheiten (Strom 1 mA) am Servo nachprüfen.
- Drehrichtung: `richtung` in `greifer.yaml`. Fährt die Referenzfahrt zu statt auf, ist sie falsch. Dann sofort abschalten.
- Baudrate: Werkseinstellung 57 600.
- Die Kraft hängt am Wirkungsgrad der Spindel, 0,36 bis 0,46. Mit Federwaage oder Kraftmesser am Pad nachmessen.
- Ob 1,0 A Dauerstrom beim Greifen den Servo zu warm macht, ist offen. Deshalb sinkt der Strom nach dem Griff auf 0,3 A.

## Grenzen

- Das Armmodell zeichnet die Finger fest halb offen. Die Kollisionshülle umfasst die volle Öffnung.
- Rutscht ein Gegenstand beim Anheben nur nach unten, bleiben die Finger offen wie zuvor. Das erkennt der Greifer nicht, nur die Kamera.
- Eine schräg stehende Schachtel dreht sich in der Attrappe nicht zwischen die Backen. Gemessen wird ihre Breite quer zu den Backen.
- Glatte, nachgiebige oder sehr leichte Gegenstände verhalten sich anders als angenommen.
