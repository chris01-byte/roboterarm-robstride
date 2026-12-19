# Aktueller Stand

Stand: 19.12.2026

## Phase

Simulation mit Bahnplanung. Der Arm läuft in der Simulation mit Motor-Attrappe, Treiber, Bahnregler und MoveIt. Er greift dort eine Dose vom Tisch, setzt sie ab und kehrt nach Ruhe zurück. 113 Prüfungen laufen ohne Hardware und ohne ROS, dazu drei Ablaufprüfungen mit ROS 2 Jazzy. Bisher wurde kein echter Motor am Bus gelesen oder bewegt.

## Entschieden

- Der Arm bekommt dieses eigene Repo. Amadeus und HomeMy binden es in einer festen Version ein.
- Reihenfolge: erst Greifen im Stand nur mit der Handkamera, danach Kopfkamera und Fahrt.
- Die Tiefe für den Griff kommt in beiden Robotern von der Handkamera Gemini 305.
- Erste Gegenstände: Dose, Becher und Schachtel bis 65 mm Breite auf einem 0,75 m hohen Tisch.
- Antrieb: J2 mit 5:1-Getriebe, alle anderen Gelenke direkt.
- Das Armmodell liegt in [`src/roboterarm_description`](src/roboterarm_description/README.md). Stufe „gerechnet“ von A3 ist erreicht: 29 Prüfungen laufen ohne Hardware, das Paket baut unter ROS 2 Jazzy.
- Nullstellung ist die stromlose Hängestellung mit der Kamera innen, zum Roboter hin. In ihr fährt der Roboter. Am HomeMy gerechnet: 11 mm Abstand zwischen Kamera und Säule, mit Schulter 20 mm weiter außen und schlankerer Glocke.
- Der Fokus der Kopfkamera OAK-D-S2 wird auf einen festen Wert gestellt.
- Gültige Geometrie ist die CAD „HomeMy_Arm_neu V1.0“ vom 19.12.2026 in [`hardware/cad/`](hardware/cad/README.md). Ältere Fassungen gelten nicht mehr.
- Drehbereich von J5 als Arbeitsstand: −10° bis +200°, mit entspannten Kabeln bei „Kamera vorn“.
- Treiber ist der freie `robstride_ros2` 0.3.0, kein eigener. Gründe und offene Punkte: [`docs/treiber.md`](docs/treiber.md).
- Zustände und Aktionen des Arms: [`contracts/zustaende.md`](contracts/zustaende.md). Start, Neustart und Fehlerbehebung geben nie frei.
- Bahnplanung mit MoveIt 2: Pilz zuerst, OMPL als Ausweg, TRAC-IK für die Kinematik. Jede Bahn wird geplant, geprüft und dann genau so gefahren.
- Zwischen Schulter und Tischkante liegen mindestens 0,25 m. Bei 0,20 m stößt schon die Haltung Bereit an die Kante.

## Empfohlen, noch nicht bestätigt

- CAN unter Linux über einen SocketCAN-Adapter nach CANable-Art, für beide Roboter derselbe.

## Offen

- Welcher Roboter den Arm zuerst bekommt und ob er am Amadeus so sitzt wie am HomeMy.
- ROS-Version des HomeMy-PCs und ob er eine NVIDIA-Grafikkarte hat.
- Lizenz dieses Repos.
- Die Gelenkgrenzen sind am CAD V1.0 noch nicht nachgeprüft. Die genauen Drehbereiche werden am gebauten Arm geprüft.
- Die neue Abstützlagerung an J1 und unter J3 ist noch nicht nachgerechnet.
- Der Weg aus Ruhe zum Vorgriff kommt immer von OMPL und sieht jedes Mal anders aus. Zu klären ist, ob ein fester, vorab geprüfter Übergang besser ist.
- Beim Fahren erreicht der Arm in der Simulation 0,50 rad/s, genau die Grenze. Geplant sind 0,4 rad/s. Mit A5 am echten Arm nachmessen.
- Bei inaktiver Hardware liefert der Treiber keine Winkel. MoveIt plant dann nur mit vorgegebener Startstellung.

## Nächster sicherer Schritt

1. A2: einen Motor am Tisch nur lesen. Kein Motor wird dabei freigegeben. Die Aufzeichnungen zeigen, ob die Attrappe sich wie der echte Motor verhält.
2. A9: das Körpermodell von HomeMy aus dem Roboter-Repo statt der Prüfszene einsetzen.
3. A4 in der Stufe „gerechnet“: Fehlerfälle an der Attrappe, vor allem das selbstständige Wiederfreigeben des Treibers.
4. A3: die Gelenkgrenzen am CAD V1.0 nachprüfen.

Der ganze Plan steht in [`docs/masterplan.md`](docs/masterplan.md).
