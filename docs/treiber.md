# Treiber für die RobStride-Motoren

Stand: 20.12.2026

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
- Mit dem Wächter (A4, siehe unten) kommt nach einem kurzen Aussetzer kein Motor mehr von selbst in Run, und eine Aktivierung am Wächter vorbei scheitert.
- Einen Sollwert hinter seiner Grenze lehnt er ab und meldet einen Fehler.

Am echten Motor ist nichts geprüft.

## Wächter gegen das selbstständige Wiederfreigeben (A4)

Verlässt ein Motor im Betrieb Run, gibt der Treiber ihn von selbst wieder frei. Das lässt sich nicht abschalten. Im Quelltext von 0.3.0 (`robstride_driver/include/robstride_driver/joint_data.hpp`, `RecoveryState::update`) schickt er den ersten Freigabebefehl sofort, noch bevor er die Zeitgrenze `run_mode_recovery_timeout_ms` prüft. Deren kleinster Wert ist 1 ms. Ist der Motor im nächsten Takt wieder in Run, gilt das als gelungen.

Deshalb steht der Wächter `arm_waechter` (`src/roboterarm_robstride`) zwischen Treiber und Bus:

| | |
| --- | --- |
| Weg der Rahmen | Treiber auf `arm_can/treiber` (sein `can_tx_topic`), Wächter auf `to_can_bus` |
| Was er prüft | nur Freigabebefehle, Typ 3 in den Bits 24 bis 28 der Kennung; alles andere geht unverändert durch |
| Wann ein Freigabebefehl durchgeht | nur während `arm/freigeben` mit true, den eine Person auslöst; höchstens 15 s |
| Sonst | gesperrt, und alle sechs Motoren bekommen Halt |
| Treiber | `run_mode_recovery_timeout_ms` und `run_mode_recovery_retry_interval_ms` 30: nach 30 ms gibt er auf und meldet einen Fehler |
| Rechenzeit | Die Weiterleitung läuft in einem eigenen Thread mit Echtzeit-Vorrang 50 (SCHED_FIFO), wie `ros2_control_node`. Dafür braucht der Prozess das Recht dazu (CAP_SYS_NICE oder `rtprio` in `limits.conf`); ohne es läuft er weiter und warnt |
| Fällt der Wächter aus | erreicht kein Rahmen den Bus, die Motoren gehen nach 0,2 s in Reset. Der Treiber meldet laut seiner Beschreibung nach 1 s einen Fehler (`transmit_failure_timeout_ms`); nicht geprüft |

Geprüft in der Simulation (`ablauf_sim.py`):

- Aktivierung am Wächter vorbei: scheitert, 18 Freigabebefehle gesperrt, kein Motor in Run.
- Kurzer Busaussetzer 0,3 s und kurzer Stromausfall 0,3 s im Betrieb: Die Motoren gehen über ihre Überwachung in Reset. Der Wächter sperrt je 6 Freigabebefehle, der Treiber meldet einen Fehler, alle Motoren bleiben in Reset, der Arm sackt in die Hängestellung.
- Gegenprobe ohne Wächter: Nach denselben Aussetzern gab der Treiber alle Motoren von selbst wieder frei (12-mal „recovered to Run mode“), und der Arm fuhr zurück in seine Haltung.
- Alter der Sollwerte beim Wächter bei 600 Rahmen je Sekunde: in `ablauf_sim` Median 1,8 bis 2,7 ms, höchstens 27 ms; in der schweren Greifsimulation meist 4 bis 7 ms, höchstens 45 ms. Die Überwachung der Motoren greift nach 200 ms.
- Sollwert hinter der Grenze (J1 nach +20°, Grenze des Treibers +13°): J1 kam auf 13,0°, der Treiber lehnte ab und meldete einen Fehler, alle Motoren in Reset, niemand gab von selbst frei.

Was die Greifsimulation dabei gezeigt hat: Mit dem Wächter fiel dort zweimal ein einzelner Motor über seine Überwachung aus Run, und alles hielt an. Eine Mitschrift zeigte, dass die Rahmen beim Wächter höchstens 18 ms alt ankamen, bei der Motor-Attrappe aber bis 343 ms. Die Attrappe, ein Python-Knoten, hatte unter Last die Rahmen liegen lassen, während ihre Physik weiterlief. Steht dagegen die ganze Attrappe still, steht auch ihre Simulationszeit, und keine Überwachung schlägt an; so kamen in einem späteren Lauf Rahmen bis 275 ms alt an, ohne dass ein Motor ausfiel. Ohne Wächter hätte der Treiber diese Motoren still wieder freigegeben; ob das in früheren Läufen geschah, ist nicht mehr nachzuprüfen. Die Attrappe holt die Rahmen jetzt in einem eigenen Knoten mit eigenem Thread ab. Ein echter Motor hat diesen Fehler nicht, seine Überwachung läuft auf eigener Hardware.

Besser wäre eine Einstellung im Treiber, die das Wiederfreigeben abschaltet. Darum könnte man das Projekt bitten; bis dahin bleibt der Wächter.

## Offene Punkte für A4 und A5

| Punkt | Bedeutung |
| --- | --- |
| Selbstständiges Wiederfreigeben | Gelöst in der Simulation mit dem Wächter, siehe oben. Ursprünglich beobachtet: Bei voller Rechnerlast hing der Bahnregler 161 ms, die Motoren gingen über ihre Überwachung in Reset, der Treiber gab sie nach 4 bis 5 Versuchen wieder frei. Am echten Arm zu prüfen in A4, Stufe ohne Bewegung. |
| Wächter in Python | Sein Verzug reicht in der Simulation. Ob er am Roboter unter Last reicht, zeigt A5; sonst in C++ neu schreiben. |
| Keine Winkel ohne Freigabe | Bei inaktiver Hardware liefert der Treiber keine Winkel. Dafür gibt es das Lesewerkzeug. |
| Kein Ausgleich der Schwerkraft | Der Treiber gibt bei Lageregelung nur Sollwinkel und Reglerwerte vor. Unter Last bleibt eine Abweichung, in der Simulation 1,7° mit 0,85 kg. |
| Brücke zum Bus | Für einen SocketCAN-Adapter gibt es `ros2_socketcan`. Für das RobStride-Board mit seriellem Anschluss müsste eine eigene Brücke entstehen. |
| Abschaltgrenzen | Der Treiber schaltet ab, wenn ein Sollwert außerhalb liegt. Seine Grenzen liegen deshalb 3° hinter den Grenzen im Vertrag, sonst könnte schon die Ruhestellung von J2 bei 0° das Einschalten verhindern. Das ist überlegt, nicht erprobt. |
| Humble | Auf dem Jetson noch nicht gebaut. |
| Rechenzeit | Der Bahnregler läuft mit 100 Hz. Hängt er länger als die Überwachung im Motor (0,2 s), fällt der Arm ab. Am Roboter braucht `ros2_control_node` deshalb Vorrang beim Rechnen und genug freie Kerne. |
