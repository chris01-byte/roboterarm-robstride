# Treiber für die RobStride-Motoren

Stand: 19.12.2026

## Entscheidung

Der Arm nutzt den freien Treiber `robstride_ros2` und bekommt keinen eigenen. Selbst geschrieben sind nur die Attrappe, das Lesewerkzeug und die Einstellung für den Arm.

| | |
| --- | --- |
| Quelle | https://github.com/s2015-turtle/robstride_ros2 |
| Fassung | 0.3.0 vom 4.11.2026, Commit `037be9f` |
| Lizenz | MIT |
| Einbindung | als fertiges Paket `ros-<distro>-robstride-ros2-control`, kein Code davon liegt in diesem Repo |
| ROS 2 | laut Projekt Humble, Jazzy, Kilted, Lyrical und Rolling |

## Warum

- Er ist ein Baustein für `ros2_control`, das auch die Bahnplanung braucht.
- Er spricht nicht direkt mit dem Bus, sondern über die Themen `to_can_bus` und `from_can_bus`. Deshalb lässt sich an derselben Stelle die Attrappe oder der echte Bus anschließen.
- Er ist laut seiner Beschreibung und seinen eigenen Tests sorgfältig abgesichert: Er prüft Einstellungen beim Start nach, lehnt Sollwerte außerhalb der Grenzen ab statt sie zu kappen, stellt die Überwachung im Motor ein und sendet beim Abschalten mehrfach Halt.
- Er kennt eine Übersetzung je Gelenk. Das braucht J2 mit dem 5:1-Getriebe.

## Geprüft

In der Simulation unter ROS 2 Jazzy, mit der Attrappe aus `roboterarm_sim`:

- Der Treiber aktiviert alle sechs Motoren und fährt eine Bahn.
- Bei inaktiver Hardware sendet er nichts an die Motoren.
- Bei Busausfall meldet er nach 0,5 s einen Fehler und gibt danach nicht von selbst wieder frei.

Am echten Motor ist nichts geprüft.

## Offene Punkte für A4 und A5

| Punkt | Bedeutung |
| --- | --- |
| Selbstständiges Wiederfreigeben | Verlässt ein Motor im Betrieb Run, versucht der Treiber 0,5 s lang, ihn wieder freizugeben. Das widerspricht der Regel, dass eine Fehlerbehebung nie von selbst freigibt. In der Simulation beobachtet: Bei voller Rechnerlast hing der Bahnregler 161 ms, die Motoren gingen über ihre Überwachung in Reset, der Treiber gab sie nach 4 bis 5 Versuchen wieder frei. Hätte der Arm dabei eine Last gehalten, wäre er erst abgesackt und dann zurückgeschnellt. Zu klären ist, ob sich das abschalten lässt oder ob die Zeit auf das Kleinstmaß gestellt wird. |
| Keine Winkel ohne Freigabe | Bei inaktiver Hardware liefert der Treiber keine Winkel. Dafür gibt es das Lesewerkzeug. |
| Kein Ausgleich der Schwerkraft | Der Treiber gibt bei Lageregelung nur Sollwinkel und Reglerwerte vor. Unter Last bleibt eine Abweichung, in der Simulation 1,7° mit 0,85 kg. |
| Brücke zum Bus | Für einen SocketCAN-Adapter gibt es `ros2_socketcan`. Für das RobStride-Board mit seriellem Anschluss müsste eine eigene Brücke entstehen. |
| Abschaltgrenzen | Der Treiber schaltet ab, wenn ein Sollwert außerhalb liegt. Seine Grenzen liegen deshalb 3° hinter den Grenzen im Vertrag, sonst könnte schon die Ruhestellung von J2 bei 0° das Einschalten verhindern. Das ist überlegt, nicht erprobt. |
| Humble | Auf dem Jetson noch nicht gebaut. |
| Rechenzeit | Der Bahnregler läuft mit 100 Hz. Hängt er länger als die Überwachung im Motor (0,2 s), fällt der Arm ab. Am Roboter braucht `ros2_control_node` deshalb Vorrang beim Rechnen und genug freie Kerne. |
