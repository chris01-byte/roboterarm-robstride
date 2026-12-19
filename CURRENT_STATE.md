# Aktueller Stand

Stand: 19.12.2026

## Phase

Armmodell gerechnet. Das Repo enthält Plan, Regeln, die CAD V1.0 und das Armmodell mit Test. Es gibt noch keinen Treiber. Bisher wurde kein Motor am Bus gelesen oder bewegt.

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

## Empfohlen, noch nicht bestätigt

- Bahnplanung mit MoveIt 2 und dem Pilz-Planer, OMPL nur als Ausweg.
- CAN unter Linux über einen SocketCAN-Adapter nach CANable-Art, für beide Roboter derselbe.
- Den freien Treiber `robstride_ros2` prüfen, bevor ein eigener entsteht.

## Offen

- Welcher Roboter den Arm zuerst bekommt und ob er am Amadeus so sitzt wie am HomeMy.
- ROS-Version des HomeMy-PCs und ob er eine NVIDIA-Grafikkarte hat.
- Lizenz dieses Repos.
- Die Gelenkgrenzen sind am CAD V1.0 noch nicht nachgeprüft. Die genauen Drehbereiche werden am gebauten Arm geprüft.
- Die neue Abstützlagerung an J1 und unter J3 ist noch nicht nachgerechnet.

## Nächster sicherer Schritt

1. A1: die übrigen Schnittstellen festschreiben (Zustände, Aktionen) und ein Testgerüst mit CAN-Attrappe anlegen. Gelenknamen, Nullstellung und Grenzen stehen in [`contracts/gelenke.md`](contracts/gelenke.md).
2. A2: einen Motor am Tisch nur lesen. Kein Motor wird dabei freigegeben.
3. A3: die Gelenkgrenzen am CAD V1.0 nachprüfen. Die Abnahme folgt am gebauten Arm mit dem Lesetreiber.

Der ganze Plan steht in [`docs/masterplan.md`](docs/masterplan.md).
