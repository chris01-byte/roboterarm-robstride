# MuJoCo: Bericht

Bericht zum Auftrag in [`mujoco_konzept.md`](mujoco_konzept.md). Nach jeder Stufe kommt ein Abschnitt dazu.

## M0: Einrichten und Rauchtest

Stand: 21.12.2026, Zweig `mujoco/m1-arm` von `main` mit Commit 910b7e4.

### Ergebnis

- Der Rauchtest aus Anhang A zeigt in allen fünf Stellungen `Abw. max 0.0000 Nm`.
- Der Echtzeitfaktor dieses Rechners liegt bei 227 bis 230, für den Arm allein ohne Kontakt. Der Rechner aus dem Konzept kam auf 66.
- Alle Pakete bauen. Alle Prüfungen bestehen, keine wird übersprungen.

Damit ist M0 nach Abschnitt 6 fertig. Die Umgebung weicht vom Konzept ab, siehe unten.

### Rechner

| | Konzept | Dieser Rechner |
| --- | --- | --- |
| System | Ubuntu 24.04 | Ubuntu 26.04, 32 Kerne |
| Python | 3.12 | im System 3.14.4, in der Umgebung 3.12.16 |
| ROS 2 | Jazzy aus apt | im System keins, in der Umgebung Jazzy aus RoboStack |
| numpy | 1.26.x | 1.26.4 |
| MuJoCo | 4.2.0 | 4.2.0 |

### Sicherheit

- Keine CAN-Schnittstelle: `ip -brief link show type can` ist leer.
- `/dev/ttyUSB0` steckt: ein Seriell-Adapter mit CH340 (`1a86:7523`). Der U2D2 des Greifers ist es nicht, der hat einen FTDI-Baustein. Der Person gemeldet. Der angemeldete Benutzer ist nicht in der Gruppe `dialout`, Programme ohne Sonderrechte können das Gerät nicht öffnen.
- Bis das geklärt ist, läuft keine ROS-Startdatei und keine Ablaufprüfung. Einrichten, Bauen, die Prüfungen ohne ROS und der Rauchtest sprechen keine Hardware an.
- Das Labornetzteil lässt sich von hier nicht prüfen. Die Person bestätigt es.
- `ROS_DOMAIN_ID=77` und `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` setzt die Umgebung selbst. Auf dem Rechner läuft zugleich ein anderes ROS-System mit ROS 2 Humble. Die eigene Domäne ist hier also wirklich nötig.

### Abweichung: pixi statt apt und venv

Auf Ubuntu 26.04 gibt es ROS 2 Jazzy nicht aus apt. Die Person hat am 21.12.2026 entschieden: ROS 2 Jazzy aus RoboStack mit pixi, so wie schon andere ROS-Arbeit auf diesem Rechner läuft. Python 3.12 und numpy 1.26 bleiben wie im Konzept, und es braucht kein sudo.

Alles liegt außerhalb des Repos in `~/venvs/mujoco`. Die Umgebung braucht 3,9 GB, dazu kommt der gemeinsame Paket-Cache von pixi.

| Datei | Inhalt |
| --- | --- |
| `pixi.toml` | die Umgebung: Kanäle `robostack-jazzy` und `conda-forge`, von PyPI `mujoco==4.2.0` und `python-fcl` |
| `aktivieren.sh` | aktiviert die Umgebung, dann Treiber und Workspace: `source ~/venvs/mujoco/aktivieren.sh` |
| `treiber_ws/` | `robstride_ros2` 0.3.0 aus der Quelle, Commit 037be9f, MIT. Nur `robstride_driver` und `robstride_ros2_control`, die Beispiele nicht. RoboStack hat den Treiber nicht. |
| `rauchtest.py` | das Skript aus Anhang A, unverändert |

Gebaut wird aus der aktivierten Umgebung mit `colcon build --symlink-install`. Die erste Zeile der Programme zeigt auf `~/venvs/mujoco/.pixi/envs/default/bin/python3.12`. Das ist die Prüfung aus M0 für diese Umgebung.

Gefunden beim Einrichten:

1. **setuptools bleibt bei 68**, wie in Ubuntu 24.04 (68.1.2). Ab 72 fehlt `tests_require`. Daran erkennt colcon pytest. Sonst startet `colcon test` unittest und meldet „NO TESTS RAN“ mit Code 5. Ab 80 fehlt `develop --editable`, dann bricht `--symlink-install` ab.
2. **MuJoCo ab 4.0** ist ein Metapaket. Der kompilierte Teil heißt `mujoco-core`, dazu kommt `mujoco-studio`. `pip install "mujoco==4.2.0"` aus dem Konzept bleibt richtig.
3. **python-fcl** gibt es nur auf PyPI. Ohne es überspringt `test_config.py` die Prüfung `test_srdf_is_up_to_date`.

Versionen, die vom Ablauf am 19.12.2026 abweichen: OpenCV 5.1.0, `dynamixel_sdk` 4.0.3 statt 4.1.0. MoveIt ist 2.12.4. Ob das die Ablaufprüfungen ändert, zeigt der erste Lauf mit der Attrappe.

Nicht in der Umgebung sind `rviz2` und `joint_state_publisher_gui`. Sie werden nur mit `rviz:=true` und für `view.launch.py` gebraucht und lassen sich mit `pixi add` nachholen.

### Ausgangsstand vor jeder Änderung

| Prüfung | Ergebnis |
| --- | --- |
| `colcon build --symlink-install` | 10 Pakete gebaut |
| `colcon test`, `colcon test-result --verbose` | 243 Prüfungen, 0 Fehler, 0 Fehlschläge, 0 übersprungen |
| `pytest` im Hauptordner | 241 bestanden |

### Rauchtest

Drei Läufe. Ausgabe des ersten, gekürzt:

```text
geladen in 0.03 s: 11 Körper, 6 Gelenke, 26 Geometrien, 7 Netze, 74998 Dreiecke
null             ... Abw. max 0.0000 Nm  Eigenkontakte [('arm_base_link', 'arm_link1')]
bereit_aehnlich  Haltemoment MuJoCo [ 0.     5.023 -1.08   1.069  0.017  0.193] ... Abw. max 0.0000 Nm
zufall0          ... Abw. max 0.0000 Nm
zufall1          ... Abw. max 0.0000 Nm
zufall2          ... Abw. max 0.0000 Nm
Fall 3 s, Endlage Grad  MuJoCo   [-58.9  -3.3  64.4   3.7  91.4  -7.6]  max rad/s [4.3  3.64 4.89 8.45 1.09 2.26]
Fall 3 s, Endlage Grad  Attrappe [-60.   -5.  153.1  -8.4  96.3  11.3]  max rad/s [0.   3.02 8.06 4.44 0.99 4.1 ]
3000 Schritte à 1 ms in 0.013 s Rechenzeit, Echtzeitfaktor 229
```

- Laden: 0,02 bis 0,03 s.
- Eigenkontakt in jeder Stellung nur `arm_base_link` mit `arm_link1`, wie in Fallstrick 3.
- Der Fall gleicht der Tabelle in Fallstrick 6 auf jede gezeigte Stelle.
- Echtzeitfaktor in drei Läufen 227, 229 und 230. Das gilt für den Arm allein ohne Kontakt. Für die ganze Szene misst T15 neu.

### Offene Punkte

- `/dev/ttyUSB0` abziehen oder benennen, Labornetzteil bestätigen. Erst dann laufen Startdateien und Ablaufprüfungen, also T5 in M1.
- Die Ablaufprüfungen mit der Attrappe sind in dieser Umgebung noch nicht gelaufen. Sie laufen vor der ersten Änderung als Ausgangsstand für T5 und T16.
- `CURRENT_STATE.md` nennt diese Umgebung noch nicht. Das kommt mit M1.

### Frage an die Person

M0 bringt nur diesen Bericht. Vorschlag: Er geht zusammen mit M1 nach `main`. Soll er früher allein gehen?
