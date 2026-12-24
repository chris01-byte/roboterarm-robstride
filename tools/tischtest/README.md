# Tischtest: Motor und Servo nur lesen

Prüft am Tisch einen einzelnen RobStride-Motor (Meilenstein A2) und den Servo des Greifers (Stufe G1). Das Programm stellt nur Fragen. Es gibt nichts frei, bewegt nichts und verstellt nichts. Gedreht wird von Hand.

## Einmal vorbereiten

Das Programm läuft unter macOS und Linux, ohne ROS. `tischtest.pyz` bringt alles mit (siehe unten). Aus dem Repo heraus braucht es `pyserial`, unter Ubuntu `sudo apt install python3-serial`.

- **Mac:** Fehlt Python, bietet macOS beim ersten `python3` die Entwicklerwerkzeuge zur Installation an. Fragt der Mac beim Einstecken, ob sich das Zubehör verbinden darf: erlauben.
- **Linux:** Dein Benutzer braucht Zugriff auf USB-Seriell-Geräte. Danach einmal ab- und wieder anmelden:

```bash
sudo usermod -aG dialout $USER
```

[`winkelscheibe.pdf`](winkelscheibe.pdf) je Motor einmal auf A4 drucken. Den Ring ausschneiden und am Gehäuse festkleben, den Zeiger auf den Abtrieb.

## Motor RS02 oder RS00

| Teil | So |
| --- | --- |
| Motor | einzeln, fest eingespannt, am Abtrieb nur der Zeiger |
| Netzteil | etwa 26 V (24 bis 30 V), auf 0,5 A begrenzt. Plus an Pin 1 des Motors, Minus an Pin 2. Polarität vorher messen |
| RobStride-USB-Board | Schalter 1 aus, Schalter 2 an. CAN_L an Pin 3, CAN_H an Pin 4, GND an Minus vom Netzteil |
| RobStride-Programm | geschlossen, zwei Programme zugleich gehen nicht |

Die Pin-Nummern stehen so im Handbuch des RS02, bei RS01 und RS03 sind sie gleich. Für den RS00 sind sie nicht nachgeprüft: im Handbuch nachsehen. Bei jedem Motor am eigenen Kabel messen, bevor Spannung anliegt.

```bash
python3 tools/tischtest rs02
```

Für den kleinen Motor `rs00` statt `rs02`. Das Programm sagt jeden Schritt an:

1. Es sucht den Motor und liest alle Werte, die er herausgibt.
2. Dauerlast: 20 Sekunden lang schickt es alle 10 ms sechs Nachrichten auf einmal, so viele wie im Betrieb für sechs Motoren. Eine davon geht an diesen Motor, die anderen fünf an Nummern ohne Motor. Danach stellt es ihm je zwei Fragen kurz hintereinander, mit wachsendem Abstand.
3. Mit Strom: Du drehst den Zeiger auf zehn Stellungen, über vier Umdrehungen und zurück.
4. Fünfmal Netzteil aus, drehen, Netzteil an. Wann der Motor aus und wieder an ist, merkt es selbst.
5. Es wertet aus und speichert alles in `~/tischtest/`.

Bewegt sich der Motor von selbst, Netzteil ausschalten.

## Servo Dynamixel XL330

**Der Servo verträgt höchstens 6 V.** Nach einem RobStride-Motor steht das Netzteil noch auf 26 V: erst umstellen und nachmessen, dann den Servo anstecken.

| Teil | So |
| --- | --- |
| Netzteil | 5,0 V, auf 0,5 A begrenzt |
| Adapter | Waveshare Bus Servo Adapter (A), Artikel 25514. Beide Jumper auf B (USB). Die 5 V an die Schraubklemme, er reicht sie direkt an den Servo weiter. Angegeben sind 9 bis 12,6 V, laut Hersteller gehen auch 5 V |
| Servokabel | Am Adapter steht D, V, G für Daten, Plus und Minus. Am Servo ist Pin 1 Minus, Pin 2 Plus, Pin 3 Daten. Am freien Kabelende nachmessen, bevor der Servo dranhängt |

Ein U2D2 oder ein OpenRB-150 geht auch.

```bash
python3 tools/tischtest xl330
```

Das Programm sucht den Servo bei allen üblichen Baudraten und liest Modell, Spannung, Temperatur und Fehler.

## Nur kurz lesen

`--kurz` stellt keine Rückfragen und lässt das Drehen weg: suchen, alle Werte lesen, Dauerlast, speichern. Gut als erster Versuch und für den Zugriff aus der Ferne.

```bash
python3 tools/tischtest rs02 --kurz
```

`--last` macht ohne Rückfragen nur die Dauerlast, das dauert rund eine halbe Minute.

```bash
python3 tools/tischtest rs02 --last
```

## Was die Auswertung sagt

| Frage | Wofür |
| --- | --- |
| Kennt der Motor seinen Winkel nach dem Einschalten? | Dann braucht der Arm keine Referenzfahrt. |
| Vergisst er ohne Strom ganze Umdrehungen? | Betrifft nur J2 mit seinem 5:1-Getriebe. |
| Wie zählt er nach dem Einschalten? | Ab Werk laut Handbuch 0 bis 360° (`zero_sta` 0). Der Arm braucht −180 bis 180°, siehe [`docs/treiber.md`](../../docs/treiber.md), Abschnitt „Winkel nach dem Einschalten“. Umstellen ist ein Schreibbefehl, das macht [`tools/einrichten`](../einrichten/README.md). |
| Ist der Encoder vor dem Getriebe lesbar? | Grundlage für den Nonius an J2. |
| Erkennt der Nonius die Umdrehung? | Probe an fünf Stellungen. Die Abnahme mit 20 Stellungen und montiertem Getriebe folgt am Arm. |
| Spannung, Momentgrenze, Halt bei Funkstille | Vergleich mit den Annahmen der Motor-Attrappe. |
| Schafft das Board die Last von sechs Motoren? | Dann reicht es für den ganzen Arm, über die Brücke in [`roboterarm_robstride`](../../src/roboterarm_robstride/README.md). Bis zum 24.12.2026 stellte der Test alle sechs Fragen demselben Motor; davon blieb gut die Hälfte ohne Antwort. |
| Wie dicht dürfen zwei Nachrichten an einen Motor folgen? | Diesen Abstand muss die Brücke zwischen zwei Nachrichten an denselben Motor einhalten, sonst geht eine verloren. |

## Wie sicher ist „nur lesen“?

- Jede Nachricht an den Motor läuft durch `ReadOnlyGate` und jeder Befehl an den Servo durch `befehl()`. Beide lassen nur Fragen durch. Prüfungen probieren alle 32 Nachrichtenarten und alle 256 Befehle.
- Die Suche beginnt mit der Frage nach der Kennung, ohne Daten. Erst wenn eine Antwort im erwarteten Format kommt, fragt das Programm weiter.
- Die Prüfungen fahren den ganzen Ablauf gegen einen nachgebildeten Motor und zählen dort jede Nachricht, die keine Frage ist.

```bash
pytest tools/tischtest/test
```

## Grenzen

- Am echten RS02 und RS00 mit dem RobStride-Board ist er am 24.12.2026 an einem Mac gelaufen. Mit dem Waveshare-Adapter noch nicht. Dass der Adapter mit dem XL330-M077 bei 5 V läuft, zeigt das Projekt `low_cost_robot` von Alexander Koch. Das Format des Boards stammt aus den Handbüchern von RS00 und RS02, die Baudrate 921600 aus dem offenen Treiber `robstride` 0.3.6.
- Die Rohwerte ab 0x2000 und 0x3000 geben RS02 und RS00 über die Leseanfrage nicht heraus (gemessen am 24.12.2026). Sie kommen nur über „Export“ aus dem RobStride-Programm.
- Ob auch die Antworten von sechs Motoren auf einmal zurückkommen, zeigt der Test nicht, dafür braucht es mehrere Motoren am Bus.
- Ein Motor, der auf CANopen oder das MIT-Protokoll umgestellt wurde, antwortet nicht.
- Geprüft unter Linux mit Python 3.9 und 3.14, gelaufen auf einem MacBook Pro. Den USB-Zugriff macht überall pyserial 3.5.

## In einer Datei

Ohne Git auf dem Rechner am Tisch: `tischtest.pyz` enthält das Programm, die Module aus diesem Repo und pyserial 3.5 (BSD, siehe [`LIZENZ.pyserial.txt`](LIZENZ.pyserial.txt)). Es startet mit `python3 tischtest.pyz rs02`. So entsteht es, im Hauptordner:

```bash
python3 tools/tischtest/packen.py tischtest.pyz
```

## Dateien

| Datei | Inhalt |
| --- | --- |
| `__main__.py` | Auswahl, Dialog, Speichern |
| `motor.py` | Fragen an den Motor, Ablauf und Auswertung |
| `servo.py` | dasselbe für den XL330 |
| `dialog.py` | Fragen, Ansagen und Ablage, auch für das Einrichtprogramm |
| `packen.py` | packt dieses oder das Einrichtprogramm in eine Datei |
| `winkelscheibe.py` | zeichnet `winkelscheibe.pdf` (braucht matplotlib) |

Anschluss und Format des Boards stehen in `anschluss.py` und `usb_board.py` unter `src/roboterarm_robstride/roboterarm_robstride/`, das nachgebildete Board für die Prüfungen in `src/roboterarm_sim/roboterarm_sim/board.py`.
