# Wie die Arm-Programme miteinander reden

Stand 23.12.2026, geprüft in der Simulation mit ROS 2 Jazzy und Fast DDS 2.14.7. Dass auch ROS 2 Humble (Fast DDS 2.6.12) dem Profil gehorcht, ist im Kleinen geprüft. Am echten Roboter noch nicht.

## Regel

Die Programme des Arms hören nur auf dem eigenen Rechner (127.0.0.1). Kein anderer Rechner im Heimnetz sieht den Arm oder kann ihn freigeben. Untereinander reden sie über UDP statt über gemeinsamen Speicher, damit ein abgestürztes Programm die anderen nicht mitreißt.

| Wer | Was zu tun ist |
| --- | --- |
| Startdateien des Arms, dazu `lesen`, `kalibrieren` und die Ablaufskripte | Nichts. Sie stellen es selbst ein, auch gegen andere Angaben in der Umgebung. |
| Der Wächter | Er sieht vor jeder Freigabe nach. Ist ein Programm des Arms aus dem Heimnetz erreichbar, verweigert er sie und nennt es. |
| Alles andere auf dem Roboter: Kameratreiber, RViz, Programme des Roboters | Redet ohne Einstellung mit dem Arm. Es ist dann aber selbst im Heimnetz sichtbar und benutzt mit anderen gemeinsamen Speicher. Besser bekommt es dieselbe Einstellung. |
| RViz oder Werkzeuge auf einem anderen Rechner | Sie sehen den Arm nicht mehr. RViz auf dem Roboter-PC starten. |

Die Einstellung für die Umgebung des Roboter-PCs, in jeder Shell, in der der Arbeitsbereich geladen ist:

```bash
eval "$(python3 -m roboterarm_robstride.netz)"
```

Ohne `eval` zeigt der Befehl die Zeilen nur an, zum Beispiel für einen Dienst beim Hochfahren.

**Rückweg, nur in der Simulation:** Vor dem Start `ROBOTERARM_HEIMNETZ` auf `offen` setzen. Dann ist der Arm wie früher aus dem Netz erreichbar, und der Wächter warnt nur noch.

```bash
ROBOTERARM_HEIMNETZ=offen ros2 launch roboterarm_bringup sim.launch.py
```

Für echte Motoren gibt es diesen Weg nicht. Nur eine Startdatei, die `netz.startumgebung(simulation=True)` aufruft, beachtet den Schalter, und nur `sim.launch.py` erlaubt dem Wächter die Ausnahme (`heimnetz_erlaubt`). Eine Startdatei für den echten Arm lässt beides weg. Sonst wäre auch der Motorbus offen, und ein fremder Rechner käme am Wächter vorbei.

## So ist es gemacht

- **Profil:** [`nur_dieser_rechner.xml`](../src/roboterarm_robstride/config/nur_dieser_rechner.xml) gibt Fast DDS einen einzigen Weg vor, UDP auf 127.0.0.1 mit 4 MB Puffer für Kamerabilder.
- **Meldetakt:** Jedes Programm meldet sich jede Sekunde bei den anderen, Fast DDS täte es alle 3 s. Das zählt nach einem Absturz, siehe [unten](#nach-einem-absturz).
- **Einstellung:** `roboterarm_robstride/netz.py` setzt das Profil. Dazu überschreibt es `ROS_AUTOMATIC_DISCOVERY_RANGE` und `ROS_LOCALHOST_ONLY`: Mit `LOCALHOST` übergeht ROS das Profil ohne Meldung und benutzt wieder gemeinsamen Speicher.
- **Prüfung vor der Freigabe:** Der Wächter liest die Netzwerktabelle des Rechners und sucht Programme des Arms, die in seiner ROS-Domäne auf eine andere Adresse als 127.0.0.1 hören. Er erkennt sie am Paket (`roboterarm_*`, `homemy_gripper`, `controller_manager`, `moveit_ros_move_group`, `ros2_socketcan`). Kommt ein anderes Programm dazu, das den Arm bewegen kann, gehört es in `ARM` in `netz.py`.
- **Prüfungen:** `ablauf_sim.py` startet ein Programm des Arms ohne die Einstellung und erwartet, dass der Wächter es nennt und nicht freigibt. `test_netz.py` prüft, ob das installierte ROS dem Profil wirklich gehorcht, `test_start.py` in `roboterarm_mujoco` jedes Programm jeder Startdatei.

## Warum nur auf dem eigenen Rechner

Von Haus aus hören ROS-Programme auf jeder Netzwerkkarte. Nachgestellt mit zwei Rechnern an einem Netz, gleiche Domäne, auf einem läuft der Arm in der Simulation:

| Versuch vom anderen Rechner | Vorher | Mit der Sperre |
| --- | --- | --- |
| Welche Teile des Arms sieht er? | alle 11 Knoten | keinen |
| `arm/freigeben` rufen, Bahnregler einschalten, fahren | gelingt, alle sechs Motoren laufen, ohne eine Person am Roboter | der Dienst ist nicht erreichbar |
| Dasselbe, während auf dem Roboter ein ROS-Programm ohne die Einstellung läuft | | er sieht nur dieses Programm |

Auch das eigene Netz des Roboters stört nicht mehr:

| Was mit dem Netz passiert | Vorher | Mit der Sperre |
| --- | --- | --- |
| Kabel ab, während der Arm eine Stellung hält | läuft weiter | läuft weiter |
| Neue Adresse im Betrieb, etwa weil sich das WLAN neu verbindet | der Arm läuft weiter, aber ein danach gestartetes Programm bekommt keine Gelenkwinkel, 4 von 4 Versuchen | läuft weiter, auch für neue Programme, 4 von 4 |
| Rechner ganz ohne Netzwerkkarte | | läuft |

Die Motorregelung bremst die Sperre nicht nachweisbar. Je 18 Läufe, abwechselnd, nach der Wanduhr und mit Kamerabildern nebenher:

| Gemessen | Vorher | Mit der Sperre |
| --- | --- | --- |
| Alter der Sollwerte am Motor, Median | 3,5 ms | 4,7 ms |
| Größtes Alter je Lauf, Median der Läufe | 33 ms | 47 ms |
| Größter Ausreißer in allen Läufen | 349 ms | 215 ms |
| Bilder mit 2 MB, 15 je Sekunde, ohne Zustellgarantie, je 3 Läufe | 100 %, 5,1 ms alt | 100 %, 5,2 ms alt |

Die Unterschiede bei den Sollwerten liegen in der Streuung (p = 0,09 und 0,25). Mit beiden Einstellungen gab es je einen Lauf, in dem Sollwerte über 200 ms alt ankamen. Die Motoren blieben dabei in Run, der Lauf ging weiter. Ob das am Roboter vorkommt, zeigt A5.

## Warum kein gemeinsamer Speicher

Auf einem Rechner reden ROS-Programme von Haus aus über gemeinsamen Speicher. Stürzt eines ab, kann dieser Weg für die anderen blockiert bleiben. Aufgefallen ist das zuerst bei der L2-Arbeit im HomeMy-Repo. Hier ist es an der Motorkette des Arms nachgestellt: Ein Programm, das wie ein Rekorder alles mithört, wird immer wieder hart beendet (`kill -9`). Die Spalte UDP stammt vom Stand vor der Sperre, UDP auf allen Netzwerkkarten.

| Versuch in der Simulation | Vorgabe, gemeinsamer Speicher | UDP |
| --- | --- | --- |
| Der Mithörer stürzt ab, die Motorkette läuft | 7 von 231 Abstürzen halten sie an | 0 von 256, mit der Sperre 0 von 120 |
| Der Wächter stürzt ab, startet neu, eine Person gibt neu frei | 24 von 24 gelingen | 24 von 24 |
| Einer von zwei Zuhörern eines Bildstroms stürzt ab (0,9 MB je Bild, mit Zustellgarantie) | Bei 2 von 40 Abstürzen bekommt der andere kein Bild mehr, auch nach 60 s nicht | 0 von 40 |
| Bilder mit 2 MB, 15 je Sekunde, ohne Zustellgarantie | 33 bis 42 % kommen an | 100 % |
| Alter der Sollwerte am Motor, Kamerabilder nebenher, je 3 Läufe | Median 1,5 bis 2,4 ms, höchstens 52 ms | Median 1,6 bis 3,3 ms, höchstens 54 ms |

- **Was bei den 7 Halten geschah:** In 4 Fällen kam über 200 ms kein Sollwert bei den Motoren an, sie schalteten sich selbst ab. In 3 Fällen bekam der Treiber 0,5 s lang keine Antwort. Beides endete damals im Halt, ein gehobener Arm sackte in die Hängestellung, und nur eine Person gab neu frei. Seit dem 24.12.2026 hielte er stattdessen ([`fallsicherheit.md`](fallsicherheit.md)). In einem der 7 Fälle half auch das nicht mehr.
- **Motorregelung:** Der Unterschied liegt im Rahmen der Streuung. Die Motoren schalteten damals erst nach 200 ms ohne Sollwert ab. Die Arm-Programme brauchen zusammen 110 bis 114 % eines Rechenkerns statt 100 bis 107 %.
- **Absturz schon beim Start:** Dabei fiel mit keiner Einstellung jemand aus, je 40 Versuche mit dem Bildstrom.
- **Mit der Sperre:** Bei der Hälfte der 120 Abstürze hatte der Mithörer selbst die Einstellung nicht und benutzte gemeinsamen Speicher. Die Motorkette lief trotzdem immer weiter.
- **Gemischt:** Hatten nur das abstürzende Programm oder zusätzlich der Bildsender die Einstellung nicht, blieb der Zuhörer in 160 Abstürzen trotzdem immer versorgt.

Die Puffer mit 4 MB sind nötig: Mit den Werten ab Werk kommen von den 2-MB-Bildern ohne Zustellgarantie nur 29 bis 43 % an. Das betrifft Kamerabilder und Punktwolken.

## Nach einem Absturz

Ein Programm, das abstürzt und neu startet, muss die anderen erst wiederfinden. Bis dahin hört niemand, was es sagt, auch kein „Arme ablegen“. Gemessen am 26.12.2026 auf 4 Kernen mit 24 Programmen nebenher, je 40 Abstürze mit `kill -9`:

| Gemessen | Takt 3 s, wie von Haus aus | Takt 1 s, seit dem 26.12.2026 |
| --- | --- | --- |
| Beide Seiten hören sich wieder, Median | 0,9 s | 0,1 s |
| im schlechtesten Fall | 3,1 s | 1,2 s |
| länger als 1,2 s | 19 von 40 | 0 von 40 |
| 24 Programme, die nur da sind, brauchen | 1,7 % eines Kerns | 4,0 % eines Kerns |

Der Wunsch kam von der PMU-Sitzung des HomeMy: Dort gibt es für alle Programme nur dieses eine Profil. Rückweg: den Abschnitt `<builtin>` im Profil entfernen.

## Grenzen

- **Nur Simulation:** ein Rechner mit 4 Kernen, Abstürze durch `kill -9`, der zweite Rechner nachgebildet.
- **Kein Schutz vor dem eigenen Rechner:** Jedes Programm auf dem Roboter kann den Arm freigeben. Nimmt eines davon Befehle aus dem Heimnetz an, etwa für eine App, muss es selbst dafür sorgen, dass nur eine anwesende Person freigibt.
- **Nur bei der Freigabe geprüft:** Startet jemand danach ein Programm des Arms ohne die Einstellung, fällt das erst bei der nächsten Freigabe auf.
- **Puffergrenze des Rechners:** `sysctl net.core.rmem_max` muss mindestens 4194304 zeigen. Bei 212992 läuft auch alles, aber ohne Zustellgarantie kommen nur 79 bis 88 % der 2-MB-Bilder an. Anheben, bis zum nächsten Neustart:

```bash
sudo sysctl -w net.core.rmem_max=4194304
```

- **Versuche wiederholen:** Jeden Lauf in eigenem Netzwerk- und Speicherbereich starten und danach alle Programme beenden. Übrig gebliebene Programme aus früheren Läufen täuschten hier zuerst Ausfälle vor.
