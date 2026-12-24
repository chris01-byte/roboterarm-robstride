# Haltetest: Hält der Motor ohne Bus?

Der erste Test, bei dem ein echter Motor Kraft bekommt, höchstens 1 Nm. Er zeigt, ob die oberste Regel am echten Motor trägt: Fällt der Bus aus, hält jeder Motor von selbst seine Stellung ([`docs/fallsicherheit.md`](../../docs/fallsicherheit.md)).

**Eine Person ist dabei und gibt frei.** Das Programm fragt danach und gibt dem Motor vorher keine Kraft. Er bekommt nie den Befehl, sich zu bewegen, nur den, dort zu bleiben, wo er steht. Dauer: etwa vier Minuten.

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
5. Er bremst nur noch, wie später beim Absenken. Du drehst eine Viertelumdrehung.
6. Der Motor geht aus. Du schaltest das Netzteil aus und drehst noch einmal langsam und dann schnell: Bremst er auch ohne Strom?

Das Ergebnis liegt in `~/haltetest/`.

## Was durchgeht

Jede Nachricht läuft durch `haltsperre.py`. Vor der Freigabe gehen nur Fragen, Halt und drei Schreibbefehle mit festem Inhalt durch: Momentgrenze 1 Nm, Überwachung aus, Betriebsart 0. Danach nur Freigabe und Sollwerte, die höchstens 1° neben der Stellung bei der Freigabe liegen, ohne Drehzahl und ohne Vorgabe von Moment. Fehler löschen, Nullpunkt, Nummer und Speichern gehen nie. Alles Geschriebene ist nach Aus- und Einschalten weg.

## Grenzen

- Die Überwachung ist aus. Stürzt das Programm ab, hält der Motor weiter: Netzteil aus.
- Geprüft an der Attrappe (`test/`, 39 Prüfungen), am echten Motor noch nicht gelaufen.
- Eine Minute ohne Bus ist keine Stunde. Wie warm ein Motor beim langen Halten wird, zeigt A5.
