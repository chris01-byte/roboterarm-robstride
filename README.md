# roboterarm-robstride

Gemeinsames Arm-Repo für zwei Roboter: Amadeus ([Roboter_ws](https://github.com/chris01-byte/Roboter_ws)) und [HomeMy](https://github.com/chris01-byte/HomeMy). Hier liegt alles, was zum Arm selbst gehört. Was vom einzelnen Roboter abhängt, bleibt im jeweiligen Roboter-Repo.

**Stand:** Der Arm läuft in der Simulation mit Motor-Attrappe, Kamera-Attrappe, Treiber, Bahnregler und Bahnplanung. Er greift dort eine Dose vom Tisch und kalibriert sich mit der Handkamera. Ein RS02 und ein RS00 sind einzeln am Tisch gemessen, bewegt hat sich noch kein Arm. Der Plan steht in [`docs/masterplan.md`](docs/masterplan.md), der aktuelle Stand in [`CURRENT_STATE.md`](CURRENT_STATE.md).

## Der Arm

| Teil | Ausführung |
| --- | --- |
| Gelenke J1 bis J4 | RobStride RS02 |
| Gelenke J5 und J6 | RobStride RS00 |
| Getriebe | J2 mit zusätzlichem 5:1-Getriebe, alle anderen Gelenke direkt |
| Bus der Motoren | CAN 2.0 mit 1 Mbit/s |
| Greifer | 0 bis 85 mm, DYNAMIXEL XL330-M077-T an eigenem TTL-Bus |
| Handkamera | Orbbec Gemini 305 am Greifer |
| Dauer-Nutzlast | 0,85 kg am Greifpunkt, gerechnet und noch nicht gemessen |

## Was hierher gehört

| Dieses Repo | Je Roboter-Repo |
| --- | --- |
| Treiber für RobStride-Motoren und Greifer | Anbaulage des Arms am Roboter |
| Armmodell mit Greifer und Handkamera | Körpermodell des Roboters für die Kollision |
| Bahnplanung | Feste Haltungen, Suchblicke und Hub |
| Werkzeuge für die Kalibrierung | Lage der Kopfkamera |
| Sehen und Greifen mit der Handkamera | Not-Halt und Stromversorgung |
| Schnittstellen und Tests | Ablauf im Verhaltensbaum |

Kalibrierdaten eines einzelnen Roboters bleiben auf dem Roboter. Im Repo liegen nur Vorlagen und künstliche Testdaten.

## Aufbau

| Pfad | Inhalt | Stand |
| --- | --- | --- |
| `docs/` | Masterplan und Entscheidungen | vorhanden |
| `hardware/cad/` | CAD des Arms als STEP mit Maßbild | vorhanden |
| `contracts/` | Schnittstellen: Gelenke, Zustände, Aktionen | vorhanden |
| `src/roboterarm_description/` | Armmodell mit Kollisionskörpern und Test | vorhanden |
| `src/roboterarm_robstride/` | Protokoll, Zuordnung Gelenk zu Motor, Lesewerkzeug | vorhanden |
| `src/roboterarm_sim/` | Motor-Attrappe mit einfachem Armmodell | vorhanden |
| `src/roboterarm_bringup/` | Startdateien und Regler, zuerst für die Simulation | vorhanden |
| `src/roboterarm_moveit_config/` | MoveIt: Planungsgruppe, Haltungen, Pilz und OMPL | vorhanden |
| `src/roboterarm_planning/` | Prüfszene, Griffe, unabhängige Kollisionsprüfung | vorhanden |
| `src/roboterarm_kalibrierung/` | Kalibrierung mit der Gemini: Lagen, Ausgleichsrechnung, künstliche Bilder | vorhanden |
| `src/roboterarm_nachmessen/` | Nachmessen mit der Gemini an einer gemeldeten Stelle, Blickstellungen, künstliche Tiefenbilder | vorhanden |
| `src/roboterarm_interfaces/`, `src/roboterarm_auftrag/` | Aufträge an den Arm: holen, abstellen, Haltung. Dazu eine Attrappe für das Programm des Roboters | vorhanden |
| `src/homemy_gripper/` | Treiber des Greifers mit Griffprüfung und Kraftschätzung, aus dem HomeMy-Repo | vorhanden |
| `src/roboterarm_greifer/` | Knoten `greifer`, Anbindung von `homemy_gripper`, Attrappe des Servos | vorhanden |
| `tools/cad/` | Werkzeuge von der STEP-Datei zum Armmodell | vorhanden |
| `tools/moveit/` | Erzeugt das SRDF aus den Kollisionskörpern | vorhanden |
| `tools/kalibrierung/` | Studie zur Brettlage, erzeugt die Aufnahmelagen | vorhanden |
| `tools/nachmessen/` | Studie zur Genauigkeit des Nachmessens | vorhanden |
| `tools/griffserie/` | 90 Griffe mit Kontaktphysik auf GitHub, auf zehn Rechner verteilt, und ihre Auswertung (C6) | vorhanden |
| `tools/greifer/` | Suche nach einer Haltung zum Tragen am Tisch | vorhanden |
| `tools/tischtest/` | Einzelnen Motor oder Servo am Tisch nur lesen, geführt und mit Auswertung (A2, G1) | vorhanden |
| `tools/einrichten/` | Motoren einrichten: CAN-Nummer, Zählung, Drehrichtung, Nullpunkt, ohne Freigabe (A4, B1) | vorhanden |
| `tools/haltetest/` | Hält ein echter Motor ohne Bus? Mit höchstens 1 Nm und Freigabe durch eine Person (A4) | vorhanden |
| `tools/kameratest/` | Handkamera am Stativ gegen den Zollstock prüfen, geführt, ohne Arm und ohne ROS (A8, C2) | vorhanden |

## Einbinden in einen Roboter

Jeder Roboter bindet dieses Repo in einer festen Version über eine `.repos`-Datei ein, nie als Kopie. So sieht sie aus:

```yaml
repositories:
  roboterarm-robstride:
    type: git
    url: https://github.com/chris01-byte/roboterarm-robstride.git
    version: <voller Commit aus main, 40 Zeichen>
```

HomeMy macht es in `integration/arm` vor, mit einem Skript, das genau diesen Commit holt und baut. Der Roboter gibt dem Arm sein Körpermodell (`ROBOTERARM_KOERPER`), das Netzprofil (`python3 -m roboterarm_robstride.netz`), die gemessene Fläche (`flaeche/kante`) und liest, wie ein Griff ausging (`arm/griff`).

## Sicherheit

Der Arm ist ein Aktor. Es gelten die Regeln in [`AGENTS.md`](AGENTS.md): keine Bewegung ohne ausdrückliche Freigabe einer anwesenden Person.

## Lizenz

Noch nicht festgelegt.
