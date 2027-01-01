# Haltetest: Hält der Motor ohne Bus?

Der erste Test, bei dem ein echter Motor Kraft bekommt, höchstens 1 Nm. Er zeigt, ob die oberste Regel am echten Motor trägt: Fällt der Bus aus, hält jeder Motor von selbst seine Stellung ([`docs/fallsicherheit.md`](../../docs/fallsicherheit.md)).

**Eine Person ist dabei und gibt frei.** Das Programm fragt danach und gibt dem Motor vorher keine Kraft. Er bekommt nie den Befehl, sich zu bewegen, nur den, dort zu bleiben, wo er steht. Dauer: etwa fünf Minuten, mit `--lang` etwa 20.

| Motor | Ergebnis |
| --- | --- |
| RS02 | **hält ohne Bus** (31.12.2026, langer Test: 10 Minuten ohne Kabel, danach 0,00° daneben, Moment höchstens 1,03 Nm) |
| RS00 | **hält ohne Bus** (31.12.2026, langer Test: 10 Minuten ohne Kabel, danach 0,11° daneben, Moment höchstens 0,94 Nm) |

Alle Werte: [Messung](../../docs/motormessung.md#zehn-minuten-ohne-rechner-an-rs00-und-rs02).

## Aufbau

Wie beim [Tischtest](../tischtest/README.md) für den Motor: einzeln, fest eingespannt, am Abtrieb höchstens der Zeiger. Das Netzteil auf 26 V, Strombegrenzung auf 2 A. Der Schalter ist in Reichweite: **Netzteil aus heißt Motor aus, das geht immer.** Alle anderen Motorprogramme sind geschlossen.

```bash
python3 tools/haltetest
```

Oder als eine Datei, die alles mitbringt, gepackt mit `python3 tools/tischtest/packen.py haltetest.pyz`.

## Ablauf

1. Das Programm sucht den Motor und prüft Spannung und Fehler.
2. Du schreibst `freigeben`. Es stellt die Momentgrenze auf 1 Nm und die Überwachung aus, liest beides zurück und gibt frei.
3. Du drehst den Abtrieb ein paar Grad gegen den Widerstand und lässt los. Er federt zurück.
4. **Du ziehst das USB-Kabel.** Eine Minute lang drehst du wieder ein paar Grad: Wehrt er sich genauso? Dann steckst du es ein. Das Programm liest zuerst, ob er noch in Betrieb ist und wo er steht, bevor es ihm etwas Neues sagt.
5. Du drehst langsam weiter gegen den Widerstand, über 5° hinaus. Dort brächte er ohne Grenze fast 2 Nm auf. Das Programm liest, ob er bei 1 Nm bleibt.
6. Danach bremst er sofort nur noch, wie später beim Absenken. Du drehst eine Viertelumdrehung.
7. Der Motor geht aus. Du schaltest das Netzteil aus, das USB-Kabel bleibt stecken. Zehn Sekunden lang drehst du erst langsam, dann ruckartig: Bremst er auch ohne Strom? Das Programm hört dabei, ob seine Elektronik vom Drehen von selbst anläuft.

Das Ergebnis liegt in `~/haltetest/`.

## Der lange Test

```bash
python3 tools/haltetest --lang
```

Den braucht die Stromplatine des HomeMy. Fällt der ganze Rechner aus, soll sie den Armen bis zu 10 Minuten den Strom lassen, und die Motoren müssen so lange allein halten. Eine Zeitgrenze im Motor fiele nach einer Minute nicht auf. Der Test ist eine von sechs Bedingungen, bevor die Funktion dort eingeschaltet wird. Die letzte ist ein Versuch am ganzen Roboter.

Statt Schritt 4 kommen drei Prüfungen:

1. **Das Programm schweigt eine Minute,** das Kabel bleibt stecken. So ist es, wenn der Treiber abstürzt. Du tust nichts.
2. **Zehn Minuten ohne Kabel.** In der ersten und in der letzten Minute drehst du ein paar Grad, dazwischen lässt du ihn in Ruhe. Das Programm sagt jede Minute, wie lange noch. Es misst auch, wie warm er wird.
3. **Zehn kurze Aussetzer:** Kabel ab, fünf Sekunden warten, Kabel dran. Nach jedem muss er noch in Betrieb sein und höchstens 1° neben seiner Stellung stehen. Beim letzten drehst du noch einmal.

Der Rechner darf dabei nicht einschlafen: Netzteil anstecken, Deckel offen lassen. Bildschirm und Rechner hält das Programm am Mac für diese Zeit selbst wach.

## Was durchgeht

Jede Nachricht läuft durch `haltsperre.py`. Vor der Freigabe gehen nur Fragen, Halt und drei Schreibbefehle mit festem Inhalt durch: Momentgrenze 1 Nm, Überwachung aus, Betriebsart 0. Danach nur Freigabe und Sollwerte, die höchstens 1° neben der Stellung bei der Freigabe liegen, ohne Drehzahl und ohne Vorgabe von Moment. Fehler löschen, Nullpunkt, Nummer und Speichern gehen nie. Alles Geschriebene ist nach Aus- und Einschalten weg.

## Grenzen

- Die Überwachung ist aus. Stürzt das Programm ab, hält der Motor weiter: Netzteil aus.
- Geprüft an der Attrappe (`test/`, 53 Prüfungen), auch mit Python 3.9 wie auf einem Mac, und der lange Test einmal in echter Dauer. An einem echten RS02 und einem echten RS00 lief der lange Test am 31.12.2026.
- Das Moment in Schritt 5 meldet der Motor selbst. Unabhängig nachmessen ließe es sich mit einem Hebel auf der Küchenwaage: 1 Nm sind bei 10 cm rund 1 kg.
- Zehn Minuten ohne Bus sind keine Stunde. Warm wird der Motor mit 1 Nm am Tisch nicht. Ob er auch warm und mit echter Last hält, zeigt erst der abgestützte Arm (A5).
