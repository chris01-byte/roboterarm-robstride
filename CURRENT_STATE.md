# Aktueller Stand

Stand: 19.12.2026

## Phase

Gerüst. Das Repo enthält Plan und Regeln, noch keinen Code. Bisher wurde kein Motor am Bus gelesen oder bewegt.

## Entschieden

- Der Arm bekommt dieses eigene Repo. Amadeus und HomeMy binden es in einer festen Version ein.
- Reihenfolge: erst Greifen im Stand nur mit der Handkamera, danach Kopfkamera und Fahrt.
- Die Tiefe für den Griff kommt in beiden Robotern von der Handkamera Gemini 305.
- Erste Gegenstände: Dose, Becher und Schachtel bis 65 mm Breite auf einem 0,75 m hohen Tisch.
- Antrieb: J2 mit 5:1-Getriebe, alle anderen Gelenke direkt.
- Der Fokus der Kopfkamera OAK-D-S2 wird auf einen festen Wert gestellt.
- Gültige Geometrie ist die CAD „HomeMy_Arm_neu V1.0“ vom 19.12.2026 in [`hardware/cad/`](hardware/cad/README.md). Ältere Fassungen gelten nicht mehr.

## Empfohlen, noch nicht bestätigt

- Bahnplanung mit MoveIt 2 und dem Pilz-Planer, OMPL nur als Ausweg.
- CAN unter Linux über einen SocketCAN-Adapter nach CANable-Art, für beide Roboter derselbe.
- Den freien Treiber `robstride_ros2` prüfen, bevor ein eigener entsteht.

## Offen

- Welcher Roboter den Arm zuerst bekommt und ob er am Amadeus so sitzt wie am HomeMy.
- ROS-Version des HomeMy-PCs und ob er eine NVIDIA-Grafikkarte hat.
- Lizenz dieses Repos.
- Lage der Kamera am hängenden Arm: Die CAD zeigt sie nach hinten, die Haltungen im Plan rechnen mit „Kamera vorn“. Zu klären, bevor die Kabel an J5 festgelegt werden.
- Die neue Abstützlagerung an J1 und unter J3 ist noch nicht nachgerechnet.

## Nächster sicherer Schritt

1. A1: Schnittstellen festschreiben (Gelenknamen, Nullstellung, Grenzen, Zustände, Aktionen) und ein Testgerüst mit CAN-Attrappe anlegen.
2. A2: einen Motor am Tisch nur lesen. Kein Motor wird dabei freigegeben.

Der ganze Plan steht in [`docs/masterplan.md`](docs/masterplan.md).
