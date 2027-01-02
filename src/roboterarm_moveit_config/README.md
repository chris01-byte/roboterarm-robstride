# roboterarm_moveit_config

Die MoveIt-Einstellung für den Arm: Planungsgruppe, feste Haltungen, Planer und Grenzen.

## Inhalt

| Datei | Inhalt |
| --- | --- |
| `config/roboterarm.srdf` | Gruppe `arm` von `arm_base_link` bis `arm_grasp_point`, die Haltungen Ruhe, Kamera vorn, Tragen, Bereit und Tragen am Tisch, die Gliederpaare ohne Kollisionsprüfung. Erzeugte Datei. |
| `config/kinematics.yaml` | Inverse Kinematik mit TRAC-IK, Lösung nahe der aktuellen Stellung. |
| `config/joint_limits.yaml` | 0,5 rad/s und 1,0 rad/s² je Gelenk, vorläufig. |
| `config/pilz_cartesian_limits.yaml` | Gerade Bahnen mit höchstens 0,1 m/s. |
| `config/pilz_industrial_motion_planner_planning.yaml` | Erster Planer: Pilz mit PTP und LIN. |
| `config/ompl_planning.yaml` | Ausweg: OMPL mit RRTConnect. Die Zeitplanung rundet Ecken höchstens 0,01 rad ab. |
| `config/moveit_controllers.yaml` | Bahnen gehen an `arm_controller`. |
| `launch/move_group.launch.py` | Startet die Planung. |
| `test/test_config.py` | 9 Prüfungen, ohne ROS. |

## Planer

| Planer | Wofür | Verhalten bei Hindernissen |
| --- | --- | --- |
| Pilz PTP | Fahrt zwischen Stellungen, alle Gelenke gleichzeitig | weicht nicht aus, verwirft eine Bahn, die anstößt |
| Pilz LIN | Anfahrt und Anheben am Gegenstand, Greifpunkt auf einer Geraden | wie PTP |
| OMPL RRTConnect | Ausweg, wenn Pilz anstößt | sucht einen Weg herum, die Bahn ist jedes Mal anders |

Pilz kommt zuerst, weil seine Bahnen vorhersehbar sind. OMPL nur, wenn Pilz keinen freien Weg hat, und dann bis zu dreimal, weil OMPL zufällig sucht.

Nach OMPL legt MoveIt die Zeit auf die Bahn und rundet dabei Ecken ab. Mit dem Standardwert von 0,1 rad traf in der Simulation eine abgerundete Ecke ein Hindernis, das die eckige Bahn noch umfahren hatte. MoveIt hat diese Bahn zu Recht verworfen. Der Wert steht jetzt auf 0,01 rad.

## Gliederpaare ohne Kollisionsprüfung

`tools/moveit/srdf_erzeugen.py` stellt die Kollisionskörper des Arms in 20 000 zufällige Stellungen innerhalb der Gelenkgrenzen. Paare, die sich dabei nie berühren, prüft MoveIt nicht. Benachbarte Glieder ebenso nicht.

| Paar | Berührungen in 20 000 Stellungen | Geprüft |
| --- | --- | --- |
| Fuß und Glied 2 | 0 | ja, immer: An der Grenze von J2 kommen sie sich auf 10 mm nahe |
| Fuß und Greifer | 6 | ja |
| Glied 1 und Greifer | 22 | ja |
| Glied 2 und Greifer | 66 | ja |
| Glied 3 und Greifer | 23 | ja |
| alle anderen 10 nicht benachbarten Paare | 0 | nein |

Nach einer Änderung am Armmodell:

```bash
python3 tools/moveit/srdf_erzeugen.py src/roboterarm_description src/roboterarm_moveit_config/config/roboterarm.srdf
```

Das braucht `pip install python-fcl` und dauert etwa 25 s. Ein Test vergleicht das SRDF mit einer neuen Rechnung, wenn `python-fcl` vorhanden ist.

## Bekannte Grenzen

- Nach einem Stromausfall schweigt `joint_states`, bis der Arm frei hängt. MoveIt plant dann nur mit vorgegebener Startstellung.
- Ausführen kann MoveIt erst nach den beiden Freigabeschritten, siehe `roboterarm_bringup`.
- Geschwindigkeit und Beschleunigung sind vorläufig, festgelegt werden sie in A5.
