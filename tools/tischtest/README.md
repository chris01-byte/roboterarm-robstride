# Tischtest: Motor und Servo nur lesen

Prüft am Tisch einen einzelnen RobStride-Motor (Meilenstein A2) und den Servo des Greifers (Stufe G1). Das Programm stellt nur Fragen. Es gibt nichts frei, bewegt nichts und verstellt nichts. Gedreht wird von Hand.

## Einmal vorbereiten

Das Programm läuft mit dem Python von Ubuntu, ohne ROS und ohne Zusatzpakete. Dein Benutzer braucht Zugriff auf USB-Seriell-Geräte. Danach einmal ab- und wieder anmelden:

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
2. Mit Strom: Du drehst den Zeiger auf zehn Stellungen, über vier Umdrehungen und zurück.
3. Fünfmal Netzteil aus, drehen, Netzteil an. Wann der Motor aus und wieder an ist, merkt es selbst.
4. Es wertet aus und speichert alles in `~/tischtest/`.

Bewegt sich der Motor von selbst, Netzteil ausschalten.

## Servo Dynamixel XL330

**Der Servo verträgt höchstens 6 V.** Am besten kommt er deshalb vor den Motoren dran: Am Netzteil 5,0 V und 0,5 A einstellen, nachmessen, dann erst den Servo anstecken. Nach einem RobStride-Motor steht das Netzteil noch auf 26 V. Der U2D2 selbst gibt keinen Strom ab.

```bash
python3 tools/tischtest xl330
```

Das Programm sucht den Servo bei allen üblichen Baudraten und liest Modell, Spannung, Temperatur und Fehler.

## Was die Auswertung sagt

| Frage | Wofür |
| --- | --- |
| Kennt der Motor seinen Winkel nach dem Einschalten? | Dann braucht der Arm keine Referenzfahrt. |
| Vergisst er ohne Strom ganze Umdrehungen? | Betrifft nur J2 mit seinem 5:1-Getriebe. |
| Wie zählt er nach dem Einschalten? | Ab Werk laut Handbuch 0 bis 360° (`zero_sta` 0). Der Arm braucht −180 bis 180°, siehe [`docs/treiber.md`](../../docs/treiber.md), offene Punkte. Umstellen ist ein Schreibbefehl und gehört nicht hierher. |
| Ist der Encoder vor dem Getriebe lesbar? | Grundlage für den Nonius an J2. |
| Erkennt der Nonius die Umdrehung? | Probe an fünf Stellungen. Die Abnahme mit 20 Stellungen und montiertem Getriebe folgt am Arm. |
| Spannung, Momentgrenze, Halt bei Funkstille | Vergleich mit den Annahmen der Motor-Attrappe. |

## Wie sicher ist „nur lesen“?

- Jede Nachricht an den Motor läuft durch `ReadOnlyGate` und jeder Befehl an den Servo durch `befehl()`. Beide lassen nur Fragen durch. Prüfungen probieren alle 32 Nachrichtenarten und alle 256 Befehle.
- Die Suche beginnt mit der Frage nach der Kennung, ohne Daten. Erst wenn eine Antwort im erwarteten Format kommt, fragt das Programm weiter.
- Die Prüfungen fahren den ganzen Ablauf gegen einen nachgebildeten Motor und zählen dort jede Nachricht, die keine Frage ist.

```bash
pytest tools/tischtest/test
```

## Grenzen

- Am echten Motor und mit dem echten Board noch nicht gelaufen. Das Format des Boards stammt aus den Handbüchern von RS00 und RS02, die Baudrate 921600 aus dem offenen Treiber `robstride` 0.3.6.
- Ob der Motor die Rohwerte ab 0x2000 und 0x3000 über die Leseanfrage herausgibt, steht nicht im Handbuch. Zwei offene Treiber lesen dort einzelne Werte. Fehlen sie, kommen sie über „Export“ aus dem RobStride-Programm.
- Ein Motor, der auf CANopen oder das MIT-Protokoll umgestellt wurde, antwortet nicht.
- Läuft unter Linux. Geprüft mit Python 3.13 und 3.14.

## In einer Datei

Ohne Git auf dem PC am Tisch: `tischtest.pyz` enthält das Programm und die beiden Module, die es braucht. Es startet mit `python3 tischtest.pyz rs02`. So entsteht es, im Hauptordner:

```bash
python3 tools/tischtest/packen.py tischtest.pyz
```

## Dateien

| Datei | Inhalt |
| --- | --- |
| `__main__.py` | Auswahl, Dialog, Speichern |
| `motor.py` | Fragen an den Motor, Ablauf und Auswertung |
| `servo.py` | dasselbe für den XL330 |
| `anschluss.py` | serieller Anschluss, Suche nach dem richtigen Adapter |
| `packen.py` | packt alles in eine Datei |
| `winkelscheibe.py` | zeichnet `winkelscheibe.pdf` (braucht matplotlib) |

Das Format des Boards steht in `src/roboterarm_robstride/roboterarm_robstride/usb_board.py`.
