# Aktueller Stand

Stand: 20.12.2026

## Phase

Simulation mit Bahnplanung, Kalibrierung, Nachmessen und Greifer. Der Arm läuft in der Simulation mit Motor-Attrappe, Kamera-Attrappen, Greifer-Attrappe, Treibern, Bahnregler und MoveIt. Er kalibriert sich am Wandbrett mit der Handkamera, misst Gegenstände an einer gemeldeten Stelle nach, greift sie mit begrenzter Kraft, hebt, trägt und stellt sie wieder ab. Die Prüfungen ohne ROS laufen mit `pytest` im Hauptordner, dazu sechs Ablaufprüfungen mit ROS 2 Jazzy. Bisher wurde kein echter Motor und kein echter Greifer-Servo gelesen oder bewegt.

## Entschieden

- Der Arm bekommt dieses eigene Repo. Amadeus und HomeMy binden es in einer festen Version ein.
- Reihenfolge: erst Greifen im Stand nur mit der Handkamera, danach Kopfkamera und Fahrt.
- Die Tiefe für den Griff kommt in beiden Robotern von der Handkamera Gemini 305.
- Die OAK findet, die Gemini greift. Die OAK erkennt die Gegenstände und meldet ihre Lage auf 5 cm. Die Gemini sucht nicht, sie misst an dieser Stelle nach und führt den Griff. In Abschnitt C wird die Stelle von Hand gemeldet.
- Greifer-Treiber eigen, über ROBOTIS' `dynamixel_sdk`: Betriebsart „Lage mit Stromgrenze“, Stromgrenze 1,0 A im Servo, Referenzfahrt gegen den Anschlag AUF, Bus-Watchdog 0,5 s. Nach dem Griff hält die Spindel, der Strom sinkt auf 0,3 A. Vertrag: [`contracts/zustaende.md`](contracts/zustaende.md), Abschnitt Greifer.
- Nachmessen über die Oberseite des Gegenstands, nach einem Suchblick aus 26 bis 32 cm und einem näheren Blick aus 18 bis 22 cm. Rechenweg: [`src/roboterarm_nachmessen`](src/roboterarm_nachmessen/README.md).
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
- Eine neue Bahn beginnt am Sollwert des Bahnreglers, nicht an der gemessenen Stellung. Sonst springt der Sollwert beim Start auf die durchhängende Stellung zurück, und der Arm sackt ruckartig nach.
- Zwischen Schulter und Tischkante liegen mindestens 0,25 m. Bei 0,20 m stößt schon die Haltung Bereit an die Kante.
- Am Tisch trägt der Arm in der eigenen Haltung „Tragen am Tisch“ (J1 −55°, J2 88°, J3 134°, J4 107°, J5 161°, J6 41°, entschieden am 20.12.2026): Gegenstand aufrecht, Greifpunkt 14 cm über der Platte, mindestens 8 cm zur Platte. Nach „Tragen“ erst, wenn der Roboter 0,22 m zurückgefahren ist. Regeln: [`contracts/gelenke.md`](contracts/gelenke.md), Abschnitt „Feste Haltungen“. Die unabhängige Bahnprüfung prüft den gehaltenen Gegenstand mit.
- HomeMy bekommt vorn am Turm einen Unitree L2 (Entscheidung im HomeMy-Repo vom 20.12.2026). Er misst unter anderem die Tischkante beim Heranfahren. Sein Gehäuse steht als Anbau in der Prüfszene. Keine feste Haltung, keine Kalibrierlage und keine Arbeitshaltung am Tisch kommt ihm näher als 3 cm. Was HomeMy über Körper, Sensoren und Tischanfahrt weiß, steht dort in `docs/knowledge/`.
- Kalibrierung am Wandbrett: 0,60 m vor der Schulter, Brettmitte 1,00 m über dem Boden, 24 Lagen. Ergebnis der Studie: Fingerspitze quer im Mittel 0,64 mm daneben. Rechenweg und Ablauf: [`src/roboterarm_kalibrierung`](src/roboterarm_kalibrierung/README.md).

## Empfohlen, noch nicht bestätigt

- CAN unter Linux über einen SocketCAN-Adapter nach CANable-Art, für beide Roboter derselbe.

## Offen

- Welcher Roboter den Arm zuerst bekommt und ob er am Amadeus so sitzt wie am HomeMy.
- ROS-Version des HomeMy-PCs und ob er eine NVIDIA-Grafikkarte hat.
- Lizenz dieses Repos.
- Die Gelenkgrenzen sind am CAD V1.0 noch nicht nachgeprüft. Die genauen Drehbereiche werden am gebauten Arm geprüft.
- Die neue Abstützlagerung an J1 und unter J3 ist noch nicht nachgerechnet.
- Der Weg aus Ruhe zum Vorgriff kommt immer von OMPL und sieht jedes Mal anders aus. Zu klären ist, ob ein fester, vorab geprüfter Übergang besser ist.
- Hängt der Regelkreis kurz, ruckt der Arm: In der voll ausgelasteten Testumgebung gab es einzelne Spitzen bis 0,78 rad/s, obwohl Bahn und Sollwert bei 0,4 rad/s bleiben. Am Roboter braucht der Regler verlässliche Rechenzeit. Zu klären in A5.
- Bei inaktiver Hardware liefert der Treiber keine Winkel. MoveIt plant dann nur mit vorgegebener Startstellung.
- Der Regler gleicht die Schwerkraft nicht aus. J3 und J4 bleiben bis 0,6° hinter dem Sollwinkel, an der Fingerspitze sind das 4 bis 6 mm. Einmal Nachstellen behebt es in der Simulation. Besser wäre eine Vorsteuerung der Schwerkraft, zu klären in A5.
- J6 lässt sich am Wandbrett nicht einmessen, sein Nullpunkt kommt nur aus B1. 0,2° sind 0,7 mm an der Fingerspitze.
- Die Ruhestellung liegt genau auf der unteren Grenze von J2. Startstellungen bis 2° außerhalb einer Grenze setzt der Planungszugang auf die Grenze, sonst würde MoveIt schon bei kleinstem Nullpunktfehler nicht planen.
- Die Nullpunkte aus der Kalibrierdatei gehören als `position_offset` in den Treiber. Diese Änderung ist noch nicht gemacht.
- Der Maßstab der Gemini-Tiefe muss auf 1 % stimmen. Bei 1 % liegt die Lage beim Nachmessen höchstens 2,6 mm daneben, bei 2 % bis 7 mm. Ob die Werkskalibrierung das schafft, zeigt B2.
- Glänzende, durchsichtige und schwarze Gegenstände sind in den künstlichen Tiefenbildern nicht abgebildet.
- „Tragen am Tisch“ gilt bis zu Tischen von 0,79 m bei Hub ganz oben. Höhere Tische, zum Beispiel Küchenarbeitsplatten, brauchen eine eigene Rechnung, spätestens mit D2.
- Die Padmitte wandert mit der Öffnung: bei 65 mm liegt sie 3,5 mm näher am Handgelenk als der Greifpunkt im Armmodell. Gehört in C3.
- Greifer vor dem ersten echten Einsatz: Drehrichtung, Stromeinheit und Kraft am Pad nachmessen. Ob 1,0 A beim Greifen den Servo zu warm macht, ist offen.
- Rutscht ein Gegenstand beim Anheben nach unten durch, merkt der Greifer das nicht. Das kann nur die Kamera prüfen.

## Nächster sicherer Schritt

1. A2: einen Motor am Tisch nur lesen. Kein Motor wird dabei freigegeben. Die Aufzeichnungen zeigen, ob die Attrappe sich wie der echte Motor verhält.
2. B2: ChArUco-Brett 200 × 150 mm drucken, steif aufziehen, Feldmaß nachmessen. Die Werkswerte der Gemini auslesen und in `kalibrierung.yaml` eintragen.
3. A9: das Körpermodell von HomeMy aus dem Roboter-Repo statt der Prüfszene einsetzen.
4. A4 in der Stufe „gerechnet“: Fehlerfälle an der Attrappe, vor allem das selbstständige Wiederfreigeben des Treibers.
5. A3: die Gelenkgrenzen am CAD V1.0 nachprüfen.
6. A7 ohne Bewegung: den Greifer-Servo am U2D2 nur lesen, Modell und Einheiten prüfen. Erst danach mit Freigabe einer Person die Referenzfahrt.
7. C2 ohne Bewegung: die Gemini auf einem Stativ über Dose, Becher und Schachtel, nachmessen gegen das Zollstockmaß. Braucht den Kameratreiber aus A8.

Der ganze Plan steht in [`docs/masterplan.md`](docs/masterplan.md).
