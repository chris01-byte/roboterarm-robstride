# Herkunft

Dieses Paket ist eine unveränderte Kopie von `src/homemy_gripper` aus dem HomeMy-Repo, Stand `main` `2ce3c86` (zuletzt geändert in `8171109`, Pull Request 2), übernommen am 20.12.2026. Nur diese Datei ist hier dazugekommen.

- Entscheidung des Besitzers vom 20.12.2026: `homemy_gripper` mit seiner Erkennung gegriffen, leer, verloren und Fehler ist der Greifer-Treiber. Er liegt im gemeinsamen Arm-Repo, weil Amadeus und HomeMy denselben Greifer tragen (Masterplan, Aufteilung der Repos).
- Vertrag und Inbetriebnahme G0 bis G5: HomeMy-Repo, `contracts/hardware/gripper-force-feedback.md`. Die ROS-Schnittstellen stehen hier in `contracts/zustaende.md`, Abschnitt Greifer.
- Angebunden in `src/roboterarm_greifer`: `anbindung.py` prüft das Servomodell, schaltet den Bus-Watchdog scharf und liest `greifer.yaml`; der Knoten `greifer` gibt die ROS-Schnittstellen.
- Gültig ist ab jetzt diese Fassung. Die Kopie im HomeMy-Repo entfällt, sobald HomeMy den Arm in einer festen Version einbindet; das entscheidet der Besitzer.
- Rückfallweg: der vorige eigene Treiber `roboterarm_greifer/treiber.py`, auf `main` bis `d214efd`.
