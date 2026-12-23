# Aktueller Stand

Stand: 23.12.2026

## Phase

Simulation mit Bahnplanung, Kalibrierung, Nachmessen und Greifer. Der Arm läuft in der Simulation mit Motor-Attrappe, Kamera-Attrappen, Greifer-Attrappe, Treibern, Bahnregler und MoveIt. Er kalibriert sich am Wandbrett mit der Handkamera, misst Gegenstände an einer gemeldeten Stelle nach, greift sie mit begrenzter Kraft, hebt, trägt und stellt sie wieder ab. Die Prüfungen ohne ROS laufen mit `pytest` im Hauptordner, dazu sechs Ablaufprüfungen mit ROS 2 Jazzy. Bisher wurde kein echter Motor und kein echter Greifer-Servo gelesen oder bewegt.

## Entschieden

- Der Arm bekommt dieses eigene Repo. Amadeus und HomeMy binden es in einer festen Version ein.
- Reihenfolge: erst Greifen im Stand nur mit der Handkamera, danach Kopfkamera und Fahrt.
- Die Tiefe für den Griff kommt in beiden Robotern von der Handkamera Gemini 305.
- Die OAK findet, die Gemini greift. Die OAK erkennt die Gegenstände und meldet ihre Lage auf 5 cm. Die Gemini sucht nicht, sie misst an dieser Stelle nach und führt den Griff. In Abschnitt C wird die Stelle von Hand gemeldet.
- Der Greifer-Treiber ist `homemy_gripper` aus dem HomeMy-Repo (Entscheidung des Besitzers vom 20.12.2026), übernommen nach [`src/homemy_gripper`](src/homemy_gripper/HERKUNFT.md). Er erkennt gegriffen, leer, verloren und Fehler aus Lage und Strom des Servos, ohne zusätzlichen Sensor, und schätzt die Kraft je Finger. Dieses Repo bindet ihn an: Modellprüfung, Bus-Watchdog 0,5 s, Knoten `greifer`. Nach dem Griff sinkt der Strom auf 0,15 A, die Spindel hält. Verträge: [`contracts/zustaende.md`](contracts/zustaende.md), Abschnitt Greifer, und im HomeMy-Repo `contracts/hardware/gripper-force-feedback.md` mit den Stufen G0 bis G5.
- Nachmessen über die Oberseite des Gegenstands, nach einem Suchblick aus 26 bis 32 cm und einem näheren Blick aus 18 bis 22 cm. Rechenweg: [`src/roboterarm_nachmessen`](src/roboterarm_nachmessen/README.md).
- Erste Gegenstände: Dose, Becher und Schachtel bis 65 mm Breite auf einem 0,75 m hohen Tisch.
- Antrieb: J2 mit 5:1-Getriebe, alle anderen Gelenke direkt.
- Das Armmodell liegt in [`src/roboterarm_description`](src/roboterarm_description/README.md). Stufe „gerechnet“ von A3 ist erreicht: 31 Prüfungen laufen ohne Hardware, das Paket baut unter ROS 2 Jazzy.
- Nullstellung ist die stromlose Hängestellung mit der Kamera innen, zum Roboter hin. In ihr fährt der Roboter. Am HomeMy gerechnet: 11 mm Abstand zwischen Kamera und Säule, mit Schulter 20 mm weiter außen und schlankerer Glocke.
- Der Fokus der Kopfkamera OAK-D-S2 wird auf einen festen Wert gestellt.
- Gültige Geometrie ist die CAD „HomeMy_Arm_neu V1.0“ vom 19.12.2026 in [`hardware/cad/`](hardware/cad/README.md). Ältere Fassungen gelten nicht mehr.
- Drehbereich von J5 als Arbeitsstand: −10° bis +200°, mit entspannten Kabeln bei „Kamera vorn“.
- Gelenkgrenzen am CAD V1.0 nachgeprüft (A3, 21.12.2026): J4 jetzt −118° bis +118°, J6 −119° bis +100°. Dort berührten sich die Nachbarglieder bei −122°/+123° und −124°, und die Grenze des Treibers 3° dahinter hätte das zugelassen. J1, J3 und J5 begrenzt nicht der Arm selbst, sondern Roboterkörper und Kabel. Die Griffplanung hält den Vorgriff 1° vor jeder Grenze, damit das Nachstellen gegen den Durchhang Platz hat. Ergebnis und Werkzeug: [`contracts/gelenke.md`](contracts/gelenke.md), `tools/cad/grenzen_pruefen.py`.
- Treiber ist der freie `robstride_ros2` 0.3.0, kein eigener. Gründe und offene Punkte: [`docs/treiber.md`](docs/treiber.md).
- Zustände und Aktionen des Arms: [`contracts/zustaende.md`](contracts/zustaende.md). Start, Neustart und Fehlerbehebung geben nie frei.
- Die Motoren gibt nur der Wächter `arm_waechter` frei (A4, 20.12.2026). Er steht zwischen Treiber und Bus und lässt Freigabebefehle nur während `arm/freigeben` durch, den eine Person auslöst. Die Wiederfreigabe des Treibers ist damit gesperrt: Verlässt ein Motor im Betrieb Run, halten alle Motoren, der Treiber meldet nach 30 ms einen Fehler, und erst eine Person gibt neu frei. Befund und Prüfung: [`docs/treiber.md`](docs/treiber.md).
- Die Arm-Programme reden über UDP statt über gemeinsamen Speicher (23.12.2026). Mit gemeinsamem Speicher hielt in der Simulation bei 7 von 231 Abstürzen eines bloßen Mithörers die Motorkette an, über UDP bei 0 von 256. Die Motorregelung stört das nicht. Die Startdateien stellen es ein, alle anderen ROS-Programme am Roboter brauchen dieselbe Einstellung: [`docs/netzwerk.md`](docs/netzwerk.md).
- Grenzen im Motor (A4, 21.12.2026): Vor jeder Freigabe schreibt der Wächter jedem Motor seine Momentgrenze und gibt erst frei, wenn alle sechs sie bestätigt haben: J1 3, J2 4 (am Gelenk 20), J3 und J4 je 6, J5 und J6 je 3 Nm, gerechnet für 0,85 kg am Greifpunkt. Eine Geschwindigkeitsgrenze kennt der Motor in der Betriebsart des Treibers nicht. Nach einem Fehler behielt der Treiber seinen alten Sollwinkel, und der Arm sprang bei der nächsten Freigabe in seine letzte Haltung zurück. Jetzt gibt der Wächter ab jeder Freigabe die Sollwerte ohne Moment weiter, bis der Bahnregler läuft, und der hält beim Einschalten die gemessene Stellung. Werte und Befund: [`docs/treiber.md`](docs/treiber.md).
- Bei Strom- oder Busausfall fällt der Arm in seine neutrale Lage, die Hängestellung. Das ist gewollt (Entscheidung vom 21.12.2026): Er hat keine Bremse und keine Dämpfung. Dasselbe gilt für jeden Halt des Wächters und für den Not-Halt. In der Simulation fiel er nach einem Halt mitten in einer Fahrt mit bis zu 10 rad/s.
- Bahnplanung mit MoveIt 2: Pilz zuerst, OMPL als Ausweg, TRAC-IK für die Kinematik. Jede Bahn wird geplant, geprüft und dann genau so gefahren.
- Eine neue Bahn beginnt am Sollwert des Bahnreglers, nicht an der gemessenen Stellung. Sonst springt der Sollwert beim Start auf die durchhängende Stellung zurück, und der Arm sackt ruckartig nach.
- Zwischen Schulter und Tischkante liegen mindestens 0,25 m. Bei 0,20 m stößt schon die Haltung Bereit an die Kante.
- Am Tisch trägt der Arm in der eigenen Haltung „Tragen am Tisch“ (J1 −55°, J2 88°, J3 134°, J4 107°, J5 161°, J6 41°, entschieden am 20.12.2026): Gegenstand aufrecht, Greifpunkt 14 cm über der Platte, mindestens 8 cm zur Platte. Nach „Tragen“ erst, wenn der Roboter 0,22 m zurückgefahren ist. Regeln: [`contracts/gelenke.md`](contracts/gelenke.md), Abschnitt „Feste Haltungen“. Die unabhängige Bahnprüfung prüft den gehaltenen Gegenstand mit.
- HomeMy bekommt vorn am Turm einen Unitree L2 (Entscheidung im HomeMy-Repo vom 20.12.2026). Er misst unter anderem die Tischkante beim Heranfahren. Sein Gehäuse steht im Körpermodell. Keine feste Haltung, keine Kalibrierlage und keine Arbeitshaltung am Tisch kommt ihm näher als 3 cm. Was HomeMy über Körper, Sensoren und Tischanfahrt weiß, steht dort in `docs/knowledge/`.
- Kalibrierung am Wandbrett: 0,60 m vor der Schulter, Brettmitte 1,00 m über dem Boden, 24 Lagen. Ergebnis der Studie: Fingerspitze quer im Mittel 0,64 mm daneben. Rechenweg und Ablauf: [`src/roboterarm_kalibrierung`](src/roboterarm_kalibrierung/README.md).
- Kontaktphysik kommt mit MuJoCo als zweite, freiwillige Physik in die Simulation (`physik:=mujoco`, Entscheidung vom 21.12.2026). Treiber, Wächter und CAN-Protokoll bleiben dabei im Spiel, die Attrappe bleibt Vorgabe. Den Auftrag hatte ein zweiter Agent: [`docs/mujoco_konzept.md`](docs/mujoco_konzept.md). Stand 22.12.2026: Alle Stufen M0 bis M4 sind fertig. Mit `physik:=mujoco` rechnen Arm, Greifer, Tisch, Körper des Roboters und Gegenstände in einem Modell mit echtem Kontakt, hinter Treiber, Wächter, CAN-Protokoll und dem echten Greifer-Treiber. `ablauf_greifen.py` schafft damit 20 von 20 Griffen und erkennt beide Fehlerfälle. Ohne `physik` bestehen alle Ablaufprüfungen wie vorher. Mit `ansicht:=true` zeigt ein Fenster die Szene, `ros2 run roboterarm_mujoco vorfuehrung` das Greifen ohne ROS. Auswertung (M4): 20 N je Finger halten Dose, Becher und Schachtel in jedem gerechneten Fall, mindestens mit 2,7-facher Reserve. Beim Tragen braucht es rund 1 N mehr als `m·g / (2·µ)`. Ergebnisse: [`docs/mujoco_bericht.md`](docs/mujoco_bericht.md).
- Den Körper des Roboters liefert das Roboter-Repo als Körpermodell im Format 1 ([`contracts/koerpermodell.md`](contracts/koerpermodell.md), A9, 21.12.2026). Alle Prozesse, die planen oder prüfen, lesen es über `ROBOTERARM_KOERPER`. `koerper_pruefen` prüft ein Modell gegen den Arm. Das HomeMy-Modell (`hardware/arm-body-model/homemy.yaml` im HomeMy-Repo) besteht: keine Berührung in 5 festen Haltungen, 24 Kalibrierlagen und 258 Arbeitshaltungen am Tisch, auch nicht mit offenem Greifer so, wie MoveIt plant.
- „Kamera vorn“ steht seit dem 21.12.2026 auf J4 50°, J5 90°. Bei J4 0° lehnt MoveIt die Haltung ab: Seine Hüllen um den offenen Greifer berühren die Glocke, die genaue Form kommt ihr bis auf 2 mm nahe. Aus der Ruhe hebt der Arm erst J4, dann dreht J5; solange er hängt, dreht sich J5 nie. Regeln und Abstände: [`contracts/gelenke.md`](contracts/gelenke.md).
- Die Simulation läuft im Gleichtakt (21.12.2026): Die Motor-Attrappe gibt die Uhr vor (`/clock`) und wartet je Reglertakt von 10 ms, bis jeder Motor in Run seinen Sollwert hat. Alle Knoten und die Ablaufskripte laufen in Simulationszeit, außer dem Wächter, dem Greifer-Treiber und der Greifer-Attrappe. Ist der Rechner überlastet, läuft alles gemeinsam langsamer statt falsch. Rückfallweg: `gleichtakt:=false`. Einzelheiten: [`src/roboterarm_sim`](src/roboterarm_sim/README.md). Auf dem Linux-PC scheiterte darin zuerst die Freigabe, weil auch der Wächter nach der Simulationsuhr lief. Seit er nach der Wanduhr läuft, besteht `ablauf_sim.py` dort im Gleichtakt mit beiden Physiken (22.12.2026).
- Auf dem Linux-PC mit Ubuntu 26.04 kommt ROS 2 Jazzy aus RoboStack über pixi, nicht aus apt (Entscheidung vom 21.12.2026). Die Umgebung liegt außerhalb des Repos in `~/venvs/mujoco`. Aufbau und Fallstricke stehen im MuJoCo-Bericht, Abschnitt M0.

## Empfohlen, noch nicht bestätigt

- CAN unter Linux über einen SocketCAN-Adapter nach CANable-Art, für beide Roboter derselbe.

## Offen

- Welcher Roboter den Arm zuerst bekommt und ob er am Amadeus so sitzt wie am HomeMy.
- ROS-Version des HomeMy-PCs und ob er eine NVIDIA-Grafikkarte hat.
- Wer im Heimnetz ROS 2 in derselben Domäne laufen hat, sieht die Dienste des Arms und könnte ihn freigeben und fahren. Vor der ersten echten Freigabe auf den Roboter-PC begrenzen. `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` taugt dafür nicht, es bringt den gemeinsamen Speicher zurück ([`docs/netzwerk.md`](docs/netzwerk.md)).
- Der Kameratreiber der Gemini (A8) muss die Aufnahmezeit in der Uhr des Rechners stempeln, nicht in Gerätezeit. Nachmessen und Kalibrierung nehmen nur Bilder, die nach dem Halt des Arms aufgenommen sind (23.12.2026). Vorher konnte ein spät angekommenes Bild aus der Fahrt die Tischhöhe um Zentimeter verfälschen ([`src/roboterarm_nachmessen`](src/roboterarm_nachmessen/README.md)).
- MuJoCo, Stufe M1: Zustimmung zu zwei Abweichungen vom Konzept, der Grenze von T4 und dem Greifpunkt der Attrappe (0,6 mm neben dem URDF). Siehe [`docs/mujoco_bericht.md`](docs/mujoco_bericht.md).
- Der Greifer-Treiber merkt nicht, wenn ein Gegenstand beim Anheben abrutscht und wieder zwischen den Backen auf dem Tisch steht. Er meldet dann weiter „gegriffen“, weil sich die Finger nicht bewegen (MuJoCo, M2). Erst wenn die Pads oben über ihn hinausfahren, meldet er „verloren“. Zu klären in A7 und C6: höher heben oder mit der Handkamera nachsehen.
- Am echten Greifer sind Silikonbacken verbaut (Angabe des Besitzers, 22.12.2026). `greifer.yaml` rechnet noch mit TPU: Reibwert 0,6 und 30 N/mm je Finger. Die Reibwerte und die Massen der Armsegmente will der Besitzer liefern. Sie ersetzen dann die Schätzwerte in `greifer.yaml` und `sim.yaml`.
- Die Zufallsplanung (OMPL) kann einen Ablauf scheitern lassen: Dreimal hintereinander streift die gefundene Bahn den Tisch, und MoveIt verwirft sie. Gesehen in 1 von 8 Läufen, unabhängig von der Physik. Siehe [`docs/mujoco_bericht.md`](docs/mujoco_bericht.md), M3.
- Fällt am Tisch der Strom aus, schlagen Hand oder Gegenstand nach 0,12 bis 0,16 s auf, mit bis zu 1,9 m/s (gerechnet, MuJoCo M4). Bei Versuchen am Tisch gehören Hände und Zerbrechliches nicht darunter. Was die Hand trägt, bleibt im Griff.
- Die Simulationsuhr im Gleichtakt geht nach 709,33 s durch Rundung um 1 ns nach. Der Regler lässt dann einen Takt aus, und einmal fehlen rund 115 ms lang die Sollwerte. Das betrifft nur Simulationen über knapp zwölf Minuten, nicht den Roboter. Die Behebung ist eine Zeile in `fake_bus_node.py`, geprüft und beschrieben in [`docs/mujoco_bericht.md`](docs/mujoco_bericht.md), M4.
- Lizenz dieses Repos.
- Die Drehbereiche am gebauten Arm nachmessen: Fertigungstoleranzen und Kabel fehlen im CAD. Besonders J4 und J6, deren Glieder sich bei −122°/+123° und −124° berühren.
- Die neue Abstützlagerung an J1 und unter J3 ist noch nicht nachgerechnet.
- Der Weg aus Ruhe zum Vorgriff kommt immer von OMPL und sieht jedes Mal anders aus. Zu klären ist, ob ein fester, vorab geprüfter Übergang besser ist.
- Hängt der Regelkreis kurz, ruckt der Arm: In der voll ausgelasteten Testumgebung gab es einzelne Spitzen bis 0,78 rad/s, obwohl Bahn und Sollwert bei 0,4 rad/s bleiben. An der Attrappe ergibt eine Lücke von 100 ms in den Sollwerten 0,85 rad/s, eine von 150 ms 1,4 rad/s. Hängt er länger als 0,2 s, gehen die Motoren über ihre Überwachung in Reset und der Arm sackt ab; wieder frei gibt nur eine Person. Am Roboter braucht der Regler verlässliche Rechenzeit. Zu klären in A5. In der Simulation tritt das seit dem Gleichtakt nicht mehr auf, dort zeigen die Abläufe die Bahn ohne diese Spitzen.
- Der Wächter ist in Python und leitet mit Echtzeit-Vorrang weiter. In der Simulation kommen die Sollwerte bei ihm im Median 2 bis 3 ms alt an, unter der Last der Greifsimulation höchstens 45 ms. Am Roboter brauchen `ros2_control_node` und der Wächter das Recht auf Echtzeit-Vorrang. Ob das unter Last reicht, zeigt A5; sonst wird er in C++ neu geschrieben.
- Für A4 offen: der Not-Halt der Stromversorgung (für den Arm wie ein Stromausfall, das ist in der Simulation geprüft). Die Grenzen im Motor sind nur an der Attrappe geprüft; ob der echte Motor `limit_torque` so annimmt, zeigt A2.
- Bei inaktiver Hardware liefert der Treiber keine Winkel. MoveIt plant dann nur mit vorgegebener Startstellung.
- Der Regler gleicht die Schwerkraft nicht aus. J3 und J4 bleiben bis 0,6° hinter dem Sollwinkel, an der Fingerspitze sind das 4 bis 6 mm. Einmal Nachstellen behebt es in der Simulation. Besser wäre eine Vorsteuerung der Schwerkraft, zu klären in A5.
- J6 lässt sich am Wandbrett nicht einmessen, sein Nullpunkt kommt nur aus B1. 0,2° sind 0,7 mm an der Fingerspitze.
- Die Ruhestellung liegt genau auf der unteren Grenze von J2. Startstellungen bis 2° außerhalb einer Grenze setzt der Planungszugang auf die Grenze, sonst würde MoveIt schon bei kleinstem Nullpunktfehler nicht planen.
- Die Nullpunkte aus der Kalibrierdatei gehören als `position_offset` in den Treiber. Diese Änderung ist noch nicht gemacht.
- Der Maßstab der Gemini-Tiefe muss auf 1 % stimmen. Bei 1 % liegt die Lage beim Nachmessen höchstens 2,6 mm daneben, bei 2 % bis 7 mm. Ob die Werkskalibrierung das schafft, zeigt B2.
- Glänzende, durchsichtige und schwarze Gegenstände sind in den künstlichen Tiefenbildern nicht abgebildet.
- „Tragen am Tisch“ gilt bis zu Tischen von 0,79 m bei Hub ganz oben. Höhere Tische, zum Beispiel Küchenarbeitsplatten, brauchen eine eigene Rechnung, spätestens mit D2.
- Die Padmitte wandert mit der Öffnung: bei 65 mm liegt sie 3,5 mm näher am Handgelenk als der Greifpunkt im Armmodell. Gehört in C3.
- Greifer vor dem ersten echten Einsatz: die Stufen G1 bis G5. Offen ist dabei, ob der XL330 den Strom an der Versorgung und ohne Vorzeichen meldet, wie `homemy_gripper` annimmt. Meldet er ihn mit Vorzeichen, bricht die Referenzfahrt oder das Greifen mit Fehler ab. Die Kraft ist bis zur Eichung in G4 ein Richtwert; in der Simulation liegt sie 13 % über der Schätzung. Ob 1,0 A beim Greifen den Servo zu warm macht, zeigt G5.
- Das HomeMy-Repo hat noch seine eigene Kopie von `homemy_gripper`. Sie entfällt, sobald HomeMy den Arm in einer festen Version einbindet. Das entscheidet der Besitzer.
- Rutscht ein Gegenstand beim Anheben nach unten durch, merkt der Greifer das nicht. Das kann nur die Kamera prüfen.
- Mit hängendem Arm darf der Hub am HomeMy in Ruhe höchstens 5 cm sinken, in „Kamera vorn“ höchstens 15 cm. Das muss die Hubsteuerung des Roboters sperren.

## Nächster sicherer Schritt

1. A2: einen Motor am Tisch nur lesen. Kein Motor wird dabei freigegeben. Die Aufzeichnungen zeigen, ob die Attrappe sich wie der echte Motor verhält.
2. B2: ChArUco-Brett 200 × 150 mm drucken, steif aufziehen, Feldmaß nachmessen. Die Werkswerte der Gemini auslesen und in `kalibrierung.yaml` eintragen.
3. A4 am echten Motor ohne Bewegung, nach A2: Der Wächter lässt einen Freigabebefehl ohne `arm/freigeben` nicht zum Motor. `limit_torque` schreiben und zurücklesen, nach Aus- und Einschalten wieder lesen, und prüfen, dass der Motor danach weiter dem Treiber antwortet.
4. A3 am gebauten Arm: ohne Strom von Hand bewegen, mit dem Lesewerkzeug die Winkel ablesen, Bild und Arm vergleichen, die Berührwinkel von J4 und J6 nachmessen.
5. A7 ohne Bewegung: G1 aus dem Vertrag von `homemy_gripper`, `python -m homemy_gripper status` am U2D2: Modell, Spannung, Temperatur. Erst danach mit einer Person G2 (Richtung, zeigt auch das Vorzeichen des Stroms) und G3 (Referenzfahrt).
6. C2 ohne Bewegung: die Gemini auf einem Stativ über Dose, Becher und Schachtel, nachmessen gegen das Zollstockmaß. Braucht den Kameratreiber aus A8.

Der ganze Plan steht in [`docs/masterplan.md`](docs/masterplan.md).
