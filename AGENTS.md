# AGENTS.md

## Zweck

Dieses Repo enthält die Software für einen sechsachsigen Roboterarm mit RobStride-Motoren, Greifer und Handkamera. Zwei Roboter binden es ein: Amadeus und HomeMy. Der Standardzustand ist Simulation oder Test ohne Bewegung. Reale Hardware kann physische Wirkung haben.

## Oberste Regel

Der Arm fällt nicht wegen Aussetzern von Bus oder Ansteuerung. Er hält seine Stellung oder senkt sich langsam ab. Fallen darf er nur, wenn im Notfall der Strom weg ist (Entscheidung des Besitzers vom 24.12.2026). Keine Änderung weicht das auf: Was einem haltenden Motor die Kraft nehmen kann, geht durch den Wächter, und `ablauf_halten.py` besteht. Näheres in `docs/fallsicherheit.md`.

## Sicherheitsregeln

1. Kein Motor und kein Greifer wird ohne ausdrückliche Freigabe einer anwesenden Person freigegeben. Einschalten, Neustart, Bereit-Zustand und Fehlerbehebung geben nie von selbst frei.
2. Erst gerechnet oder simuliert, dann an der Hardware ohne Bewegung, danach nur ein begrenzter beaufsichtigter Realtest.
3. Keine Tokens, Schlüssel, Zugangsdaten, Wohnungsdaten, Kamerabilder, Karten oder ROS-Bags committen.
4. Änderungen an Sicherheit, Sensoren, Bus und Kalibrierung bleiben je Änderung getrennt und brauchen einen Rückfallweg.
5. Keine unbekannten Hardware- oder Konfigurationsdateien überschreiben.
6. Ein Werkzeug, das nur lesen soll, sendet nie eine Freigabe, einen Sollwert oder einen Schreibbefehl an einen Motor. Ein Test belegt das.
7. Ein Vorschlag aus Erkennung oder Griffberechnung ist nie eine Bewegungsfreigabe.
8. Fällt der Strom aus, fallen J2, J4 und J6 in die Hängestellung. Der Bereich unter dem Arm bleibt bei Tests frei.
9. Die Motoren halten auch ohne Programm weiter. Vor dem Beenden den Arm absenken: `arm/freigeben` mit false.

## Was ins Repo gehört

- Hierher: Treiber, Armmodell, Bahnplanung, Werkzeuge für die Kalibrierung, Sehen und Greifen mit der Handkamera, Schnittstellen, Tests.
- Ins Roboter-Repo: Anbaulage, Körpermodell, feste Haltungen, Hub, Lage der Kopfkamera, Not-Halt und Strom, Ablauf.
- Kalibrierdaten eines einzelnen Roboters bleiben auf dem Roboter. Im Repo liegen nur Vorlagen und künstliche Testdaten.

## Arbeitsweise

- Zuerst `CURRENT_STATE.md` lesen, danach in `docs/masterplan.md` nur den betroffenen Meilenstein.
- Eine Branch-Änderung hat ein fachliches Thema und nennt ihren Meilenstein.
- Vor Parameteränderungen messen oder einen klaren Test formulieren.
- Jeder Meilenstein hat eine Abnahme. Tests, bekannte Grenzen und Rückfallweg stehen in der Dokumentation.
- Die Pakete bauen auf beiden Rechnern: Jetson mit ROS 2 Humble und Linux-PC.
- Fremden Code nur mit geprüfter Lizenz und festgehaltener Quelle übernehmen.
- Nach einer Entscheidung `CURRENT_STATE.md` und den Masterplan anpassen.
- `main` bleibt ein nachvollziehbar getesteter Stand.
