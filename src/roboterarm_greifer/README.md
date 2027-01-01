# roboterarm_greifer

Der 85-mm-Greifer mit DYNAMIXEL XL330-M077-T im Arm, Meilenstein A7 des Masterplans: der ROS-Knoten `greifer`, die Anbindung an den Treiber und eine Attrappe des Servos für die Simulation.

Treiber, Griffprüfung und Kraftschätzung kommen aus [`homemy_gripper`](../homemy_gripper/README.md), übernommen aus dem HomeMy-Repo (Entscheidung des Besitzers vom 20.12.2026, Herkunft in [`HERKUNFT.md`](../homemy_gripper/HERKUNFT.md)). Dessen Vertrag mit den Inbetriebnahmestufen G0 bis G5 liegt im HomeMy-Repo: `contracts/hardware/gripper-force-feedback.md`.

Stand: in der Simulation geprüft. Am echten Greifer ist noch nichts gelesen oder bewegt.

Konstruktion des Greifers: HomeMy-Repo, `hardware/gripper/85mm-xl330`. Die Kinematik der Attrappe ist hier unabhängig von `homemy_gripper` geschrieben; beide stimmen mit den Kennwerten der Konstruktion überein.

## Inhalt

| Pfad | Inhalt |
| --- | --- |
| `config/greifer.yaml` | Servo, Ströme, Kraftgrenze, Annahmen der Attrappe |
| `roboterarm_greifer/anbindung.py` | `homemy_gripper` mit den Regeln dieses Repos: Modellprüfung, Bus-Watchdog, Geduld bei verlorenen Antworten, Suche nach dem Adapter, Einstellungen, ohne ROS |
| `roboterarm_greifer/steuerung.py` | was der Knoten tut, ohne ROS: verbinden, freigeben, fahren, greifen, überwachen und Aussetzer überstehen |
| `roboterarm_greifer/gedaechtnis.py` | merkt sich über Stromausfall und Neustart, wo der Greifer steht, ohne ROS |
| `roboterarm_greifer/greifer_node.py` | Knoten `greifer`: Dienste, Aktion, Zustand |
| `roboterarm_greifer/kinematik.py` | Öffnung, Spindel und Servo-Umdrehungen, Wandern der Pads, Kraft aus dem Motorstrom; für die Attrappe |
| `roboterarm_greifer/xl330.py` | Steuertabelle des Servos, Protocol 2.0 für die Attrappe |
| `roboterarm_greifer/attrappe.py` | Servo am Pseudo-Terminal, Mechanik, Gegenstände, ohne ROS |
| `roboterarm_greifer/attrappe_node.py` | Knoten `greifer_attrappe` für die Simulation |
| `test/test_greifer.py` | 23 Prüfungen: Kinematik, Protokoll, Attrappe und `homemy_gripper` an der Attrappe über `dynamixel_sdk` |
| `test/test_steuerung.py` | 20 Prüfungen: USB-Kabel, hängender Rechner, Wackelkontakt, zwei Adapter |
| `test/test_gedaechtnis.py` | 34 Prüfungen: Stromausfall, Neustart, gedrehte Spindel, beschädigte Datei |
| `test/test_offen.py` | 3 Prüfungen: Das geöffnete Greifernetz der Planung (`greifer_offen.py`) passt zur Kinematik hier |

Schnittstellen und Regeln stehen im Vertrag [`contracts/zustaende.md`](../../contracts/zustaende.md), Abschnitt Greifer.

## Wie der Greifer arbeitet

1. **Verbinden:** Anschluss öffnen, Modell 1190 prüfen, Moment aus. Die Spindel hält, was der Greifer hat.
2. **Freigeben, nur durch eine Person:** Betriebsart „Lage mit Stromgrenze“, Stromgrenze 1,0 A ins EEPROM, Bus-Watchdog 0,5 s, Moment an. War der Servo stromlos, gilt die Referenz weiter, wenn er noch dort steht, wo er stand.
3. **Referenzfahrt:** Mit 250 mA Richtung AUF, bis der Servo am Anschlag mit vollem Strom steht. Dort beginnt die Zählung, danach öffnet er auf 85 mm. Eine Person prüft, dass er weit offen steht.
4. **Öffnen:** auf die verlangte Öffnung, mit 300 mA.
5. **Greifen:** Ziel ist ganz zu. Den Strom rechnet `homemy_gripper` aus der verlangten Kraft je Finger. Bleiben die Finger vor dem Zusammentreffen stehen und liegt der Strom bei mindestens 60 % des Sollstroms, ist gegriffen. Bei 1,5 mm oder enger war nichts da. Danach sinkt der Strom auf 150 mA, die Spindel hält die Kraft.
6. **Halten prüfen:** Der Knoten fragt mit 5 Hz. Schließt der Greifer um mehr als 3 mm weiter, ist der Gegenstand weg. Ab 65 °C geht das Moment aus.

## Wenn das USB-Kabel wackelt

Bis zum 25.12.2026 brauchte der Greifer nach einem einzigen Aussetzer einen Neustart seines Programms. Riss die Verbindung mitten in einer Nachricht ab, merkte sich `dynamixel_sdk` den Anschluss für immer als belegt („Port is in use!“). Riss sie zwischen zwei Nachrichten ab, stürzte der Knoten ab. Jetzt baut er die Verbindung neu auf.

| Was passiert | Was der Greifer tut |
| --- | --- |
| Eine einzelne Antwort fehlt oder ist verstümmelt | fragt bis zu dreimal, niemand merkt etwas |
| Bis 5 s nicht erreichbar | hält weiter und macht von selbst weiter |
| Länger als 5 s | hält weiter. Eine Person gibt neu frei, dann kann er absetzen, ohne neue Referenzfahrt |
| Servo ohne Strom | hält weiter und weiß danach noch, wo er steht. Eine Person gibt neu frei, dann kann er absetzen |
| Servo ohne Strom, und die Spindel wurde gedreht oder war gerade in Bewegung | sagt, dass er nicht mehr weiß, wo er steht. Freigabe und Referenzfahrt durch eine Person; dabei öffnet er ganz, also den Gegenstand vorher abstützen |
| Mitten im Schließen oder Öffnen | bleibt spätestens nach 0,5 s stehen, die Aktion endet abgebrochen, der Befehl lässt sich wiederholen (`wiederholen` in `greifer/status`). Bei einem Auftrag tut der Arm das selbst |
| Der Rechner hängt | wie bei gezogenem Kabel |

Die Zahl `aussetzer` in `greifer/status` zählt mit. Steigt sie im Betrieb, ist ein Kabel oder Stecker locker.

Nach dem Stecken gibt Linux dem Adapter manchmal eine andere Nummer, etwa `ttyACM1`. Steckt nur ein Waveshare-Adapter, findet der Knoten ihn trotzdem. Mit zwei Armen gehört in `greifer.yaml` der feste Name:

```bash
ls /dev/serial/by-id
```

## Nach einem Stromausfall

Die Spindel hemmt selbst, der Greifer steht also noch, wo er stand. Der Servo kennt nach dem Einschalten aber nur noch seinen Winkel innerhalb einer Umdrehung ([Handbuch des XL330-M288](https://emanual.robotis.com/docs/en/dxl/x/xl330-m288/), gleiche Baureihe, Suchauszug vom 25.12.2026), nicht die wievielte es war. Deshalb schreibt der Knoten in jeder Ruhelage auf, wo er steht, und vergleicht danach den Winkel. Passt er auf 40 Pulse (3,5° am Servo), rechnet er die fehlenden Umdrehungen dazu.

- **Vor jeder Fahrt** wirft er den Zettel weg. Fällt der Strom dann aus, verlangt er die Referenzfahrt.
- **Die Datei** liegt in `~/.local/state/roboterarm/`, je Anschluss eine eigene. Mit `stellung_datei:=''` merkt er sich nichts über einen Neustart hinweg, so macht es die Simulation.
- **Nach Arbeiten am Greifer**, etwa mit gedrehter Spindel, neuem Servo oder der Befehlszeile von `homemy_gripper`: Referenzfahrt.
- **Meldet er nach einem Stromausfall „steht nicht mehr, wo er war“** und niemand hat ihn angefasst, ist die Spindel gekrochen. Dann hemmt sie nicht genug, und das gehört geklärt, bevor er wieder etwas trägt.

## Die Kraft

`homemy_gripper` nimmt an, dass der XL330 den Strom an der Versorgung misst. Im Stand gilt dann Motorstrom = √(Strom × Spannung ÷ Wicklungswiderstand). In der Simulation gibt das:

| Vorgabe je Finger | Strom | Schätzung | Kraft in der Attrappe |
| --- | --- | --- | --- |
| 10 N | 107 mA | 10,0 N | 11,3 N |
| 20 N | 427 mA | 20,0 N | 22,6 N |
| 28 N, die Obergrenze | 836 mA | 28,0 N | 31,6 N |

Die Attrappe rechnet mit dem Spindel-Wirkungsgrad 0,46, `homemy_gripper` mit 0,41. Daher liegt die Kraft 13 % über der Schätzung, innerhalb der ±25 %, die der Vertrag vor der Eichung zulässt. Erst die Eichung mit der Küchenwaage in G4 macht die Kraft zu einem Messwert.

Die Kinematik der Konstruktion, gerechnet mit dem Motorstrom:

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

- Strom wie von `homemy_gripper` angenommen: Der Servo misst und regelt den Eingangsstrom, im Stand ist der Motorstrom √(Strom × 5 V ÷ 3,4 Ω). Gemeldet wird der Eingangsstrom ohne Vorzeichen. Mit `strommessung: motor` rechnet sie wie vorher mit dem Motorstrom.

- Spindel und Gestänge aus `kinematik.py`, Anschlag AUF bei 91 mm, Pads pressen sich unter 0 mm zusammen.
- Selbsthemmung: Ein Gegenstand drückt die Finger nicht auf. Ohne Moment steht die Welle.
- Der Servo fährt, bis er das Ziel erreicht oder die Stromgrenze nicht weiter reicht.
- Nach dem Einschalten zählt der Servo die Lage neu innerhalb einer Umdrehung.
- Bus-Watchdog: Kommt länger kein Paket, bleibt der Servo stehen und nimmt keine Sollwerte an, bis der Watchdog gelöst wird.
- USB-Kabel ziehen (`sim/greifer/usb`), dem Servo den Strom nehmen (`sim/greifer/strom`) und einzelne Antworten verschlucken.
- Gegenstände: Steht einer zwischen den Pads, schiebt der erste Finger ihn zur Mitte. Geklemmt geht er mit dem Greifer mit. Reicht die Reibung nicht für sein Gewicht, rutscht er beim Anheben heraus. Beim Öffnen bleibt er stehen, wenn er höchstens 1 cm über dem Tisch ist, sonst fällt er.

Annahmen, keine Messwerte: Steifigkeit 24 N/mm je Finger, Reibwert der Silikonbacken 0,25 auf glatten Dingen und 0,55 auf Pappe ([Herleitung](../../docs/mujoco_bericht.md)), Massen Dose 0,40 kg, Becher 0,25 kg, Schachtel 0,20 kg, Wirkungsgrad der Spindel 0,46.

## Prüfen

```bash
pytest src/roboterarm_greifer/test src/homemy_gripper/test
```

Braucht `dynamixel_sdk` (`ros-jazzy-dynamixel-sdk` oder `pip install dynamixel-sdk`) und `pyserial`. Der ganze Griff mit Arm, Kamera und Greifer steht in `roboterarm_bringup`, siehe `greifen_sim.launch.py` und `test/ablauf_greifen.py`.

## Vor dem ersten echten Einsatz (A7)

Die Stufen G0 bis G5 aus dem Vertrag von `homemy_gripper`, mit dessen Befehlszeile `python -m homemy_gripper`, eine Person am Greifer. Dazu aus diesem Repo:

- Ob der XL330 den Strom ohne Vorzeichen meldet, wie `homemy_gripper` annimmt, zeigt G1. Meldet er ihn mit Vorzeichen, bricht die Referenzfahrt oder das Greifen mit Fehler ab; dann vor G3 anpassen.
- Ob er den Strom an der Versorgung misst, zeigt erst die Eichung in G4. Bis dahin ist die Kraft ein Richtwert.
- Die Drehrichtung aus G2 kommt als `servo.richtung` nach `greifer.yaml`.
- Die Eichung aus G4 bleibt auf dem Roboter (`~/.config/homemy/greifer_kalibrierung.json`). Der Knoten liest sie, wenn sie da ist.
- Ob 1,0 A beim Greifen den Servo zu warm macht, zeigt G5. Ab 65 °C geht das Moment aus.
- Nach G3: einen Gegenstand greifen, dem Servo die 5 V nehmen und am Greifer rütteln, wie es beim Fahren vorkommt. Die Spindel darf nicht nachgeben: Nach dem Einschalten muss der Knoten „steht noch, wo er war“ melden. Dasselbe fünfmal bei verschiedenen Öffnungen; die Abweichung zeigt, ob 40 Pulse passen (`TOLERANZ` in `gedaechtnis.py`).
- Nach G3, mit einer Person am Greifer: beim Halten das USB-Kabel zwei Sekunden ziehen. Laut [Handbuch](https://emanual.robotis.com/docs/en/dxl/x/xl330-m077/) (Suchauszug vom 25.12.2026) steht der Servo dann, `Bus Watchdog` ist −1, die Sollwerte sind gesperrt, und eine 0 löst das. So macht es auch die Attrappe. Ob das Moment dabei an bleibt, sagt das Handbuch nicht. Schaltet er es ab, geht es nicht von selbst weiter, sondern der Knoten verlangt eine Person.

## Grenzen

- Das Armmodell zeichnet die Finger fest halb offen. Die Kollisionshülle umfasst die volle Öffnung.
- Rutscht ein Gegenstand beim Anheben nur nach unten, bleiben die Finger offen wie zuvor. Das erkennt der Greifer nicht, nur die Kamera.
- Eine schräg stehende Schachtel dreht sich in der Attrappe nicht zwischen die Backen. Gemessen wird ihre Breite quer zu den Backen.
- Glatte, nachgiebige oder sehr leichte Gegenstände verhalten sich anders als angenommen.
