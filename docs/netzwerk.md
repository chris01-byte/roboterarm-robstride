# Wie die Arm-Programme miteinander reden

Stand 23.12.2026, geprüft in der Simulation mit ROS 2 Jazzy und Fast DDS 2.14.7. Am echten Roboter noch nicht.

## Regel

Alle ROS-Programme am Roboter laufen mit dieser Einstellung:

```bash
export FASTDDS_BUILTIN_TRANSPORTS='UDPv4?sockets_size=4MB'
```

- **Startdateien des Arms:** Sie setzen das selbst, wenn die Umgebung nichts anderes vorgibt.
- **Alles andere am Roboter:** Kameratreiber, RViz und eigene Skripte bekommen die Zeile über die Umgebung des Roboter-PCs.
- **Zurück zur Vorgabe von Fast DDS:** vor dem Start `export FASTDDS_BUILTIN_TRANSPORTS=DEFAULT`.
- **Nicht zusammen mit `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`:** Dann übergeht ROS die Einstellung ohne Meldung und benutzt wieder gemeinsamen Speicher. So steht es zurzeit in der Umgebung auf dem Linux-PC.
- **Prüfung:** `ablauf_sim.py` schlägt fehl, wenn ein Programm der Motorkette am gemeinsamen Speicher hängt, ohne dass die Umgebung es verlangt. `test_start.py` in `roboterarm_mujoco` prüft ohne Simulation, dass jedes Programm jeder Startdatei die Einstellung bekommt, mit beiden Physiken.

## Warum

Auf einem Rechner reden ROS-Programme von Haus aus über gemeinsamen Speicher. Stürzt eines ab, kann dieser Weg für die anderen blockiert bleiben. Aufgefallen ist das zuerst bei der L2-Arbeit im HomeMy-Repo. Hier ist es an der Motorkette des Arms nachgestellt: Ein Programm, das wie ein Rekorder alles mithört, wird immer wieder hart beendet (`kill -9`).

| Versuch in der Simulation | Vorgabe, gemeinsamer Speicher | Neue Einstellung |
| --- | --- | --- |
| Der Mithörer stürzt ab, die Motorkette läuft | 7 von 231 Abstürzen halten sie an | 0 von 256 |
| Der Wächter stürzt ab, startet neu, eine Person gibt neu frei | 24 von 24 gelingen | 24 von 24 |
| Einer von zwei Zuhörern eines Bildstroms stürzt ab (0,9 MB je Bild, mit Zustellgarantie) | Bei 2 von 40 Abstürzen bekommt der andere kein Bild mehr, auch nach 60 s nicht | 0 von 40 |
| Bilder mit 2 MB, 15 je Sekunde, ohne Zustellgarantie | 33 bis 42 % kommen an | 100 % |
| Alter der Sollwerte am Motor, Kamerabilder nebenher, je 3 Läufe | Median 1,5 bis 2,4 ms, höchstens 52 ms | Median 1,6 bis 3,3 ms, höchstens 54 ms |

- **Was bei den 7 Halten geschah:** In 4 Fällen kam über 200 ms kein Sollwert bei den Motoren an, sie schalteten sich selbst ab. In 3 Fällen bekam der Treiber 0,5 s lang keine Antwort. Beides endet im Halt, ein gehobener Arm sackt in die Hängestellung, und nur eine Person gibt neu frei. In einem der 7 Fälle half auch das nicht mehr.
- **Motorregelung:** Der Unterschied liegt im Rahmen der Streuung. Die Motoren schalten erst nach 200 ms ohne Sollwert ab. Die Arm-Programme brauchen zusammen 110 bis 114 % eines Rechenkerns statt 100 bis 107 %.
- **Absturz schon beim Start:** Dabei fiel mit keiner Einstellung jemand aus, je 40 Versuche mit dem Bildstrom.
- **Gemischt:** Hatten nur das abstürzende Programm oder zusätzlich der Bildsender die Einstellung nicht, blieb der Zuhörer in 160 Abstürzen trotzdem immer versorgt.
- **Ablaufprüfungen:** Alle sechs bestehen mit den neuen Startdateien, Greifen 10 von 10.

`sockets_size=4MB` vergrößert die Empfangspuffer. Mit `UDPv4` allein kommen von den 2-MB-Bildern ohne Zustellgarantie nur 29 bis 43 % an. Das betrifft Kamerabilder und Punktwolken.

## Grenzen

- **Nur Simulation:** ein Rechner mit 4 Kernen, Abstürze durch `kill -9`. Wo genau Fast DDS hängen bleibt, ist nicht untersucht.
- **Puffergrenze des Rechners:** `sysctl net.core.rmem_max` muss mindestens 4194304 zeigen. Bei 212992 läuft auch alles, aber ohne Zustellgarantie kommen nur 79 bis 88 % der 2-MB-Bilder an. Anheben, bis zum nächsten Neustart:

```bash
sudo sysctl -w net.core.rmem_max=4194304
```

- **Heimnetz:** Wer im selben Netz ROS 2 in derselben Domäne laufen hat, erreicht den Arm, vorher wie nachher. `LOCALHOST` verhindert das, bringt aber den gemeinsamen Speicher zurück. Ein XML-Profil für Fast DDS mit UDP nur auf 127.0.0.1 schafft beides, in einem kurzen Versuch bestätigt. Eingebaut ist es noch nicht.
- **Versuche wiederholen:** Jeden Lauf in eigenem Netzwerk- und Speicherbereich starten und danach alle Programme beenden. Übrig gebliebene Programme aus früheren Läufen täuschten hier zuerst Ausfälle vor.
