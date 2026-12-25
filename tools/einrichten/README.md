# Motoren einrichten

Macht aus neuen RobStride-Motoren die sechs Motoren des Arms: CAN-Nummer, Zählung und Nullpunkt. Das Programm gibt keinen Motor frei und bewegt nichts. Bewegt wird von Hand.

Im Gegensatz zum [Tischtest](../tischtest/README.md) schreibt es in den Motor. Am 25.12.2026 hat es den ersten echten Motor eingerichtet, einen RS02 als J2 ([Messung](../../docs/motormessung.md)).

## Reihenfolge

| Schritt | Wo | Befehl | Dauer |
| --- | --- | --- | --- |
| 1. Lesen | am Tisch, ein Motor | `tischtest rs02` | einmal je Motortyp |
| 2. Nummer und Zählung | am Tisch, ein Motor | `einrichten nummer J2` | etwa 1 Minute je Motor |
| 3. Nullpunkt | am hängenden Arm, alle Motoren am Bus | `einrichten nullpunkt` | etwa 5 Minuten je Arm |

Den Nullpunkt gibt es erst am zusammengebauten Arm. Am Tisch weiß niemand, wie der Motor später eingebaut wird.

## Nummer und Zählung

Aufbau wie beim [Tischtest](../tischtest/README.md#motor-rs02-oder-rs00): ein Motor allein am Board, 26 V, höchstens 0,5 A.

```bash
python3 tools/einrichten nummer J2
```

1. Es liest den Motor und legt alle Werte in einer Datei ab.
2. Es zeigt, was es ändern will, und fragt.
3. Es schreibt Nummer und Zählung, liest beides zurück und speichert im Motor.
4. Du drehst den Abtrieb auf etwa −90° und schaltest das Netzteil aus und wieder ein. **Ab dem Ausschalten nicht mehr drehen**, sonst meldet es einen Fehler bei der Zählung, obwohl alles stimmt. Dann einfach noch einmal starten.
5. Es prüft, ob alles geblieben ist.

Danach ein Schild auf den Motor kleben und das Netzteil ausschalten, bevor der nächste drankommt.

**Immer nur ein Motor am Board.** Ab Werk haben alle dieselbe Nummer. Hängen zwei daran, bekämen beide die neue.

| Arm | J1 | J2 | J3 | J4 | J5 | J6 |
| --- | --- | --- | --- | --- | --- | --- |
| rechts | 1 | 2 | 3 | 4 | 5 | 6 |
| links, mit `--links` | 11 | 12 | 13 | 14 | 15 | 16 |

Am HomeMy sollen beide Arme an einem CAN-Bus hängen, dann darf es keine Nummer zweimal geben. Mit zwei getrennten Bussen helfen verschiedene Nummern auch: Ist das Kabel des falschen Arms gesteckt, antwortet niemand, und es bewegt sich nicht der falsche Arm.

## Nullpunkt

Der Arm hängt frei, die Kamera innen, der Greifer zu. Alle sechs Motoren stecken am Bus und haben ihre Nummer.

```bash
python3 tools/einrichten nullpunkt
```

1. **Zuordnung und Drehrichtung:** Du bewegst nacheinander jedes Gelenk von Hand, das Programm sagt wie. Es merkt selbst, welcher Motor sich dreht und wie herum er zählt. Passt der Motor nicht zum Gelenk, bricht es ab, bevor etwas geschrieben ist.
2. **Nullstellung:** Du richtest den Arm aus. J1 bis J4 und J6 werden hier auf null gesetzt.
3. **J5:** Du drehst die Kamera genau nach vorn. Das Programm zeigt den gedrehten Winkel und verlangt 90° auf 5° genau.
4. **Probe:** Motorstrom aus und wieder ein. Jedes Gelenk muss danach denselben Winkel melden.

Für einzelne Gelenke, etwa nach einem Motortausch: `nullpunkt J5`. Für den linken Arm mit `--links`.

Auf etwa 1° genau ausrichten reicht für den Anfang. Die feine Ausrichtung kommt mit B1, die Werte von J2 bis J5 rechnet danach die Kalibrierung (B3).

Meldet das Programm eine Drehrichtung, die nicht in `motoren.yaml` steht, gehört sie dort eingetragen, **bevor** der Arm zum ersten Mal freigegeben wird. Sonst fährt das Gelenk in die falsche Richtung. Die Werte stehen in der Datei.

## Nur nachsehen

```bash
python3 tools/einrichten pruefen
```

Listet jeden Motor am Bus mit Nummer, Typ, Zählung und Winkel. Liest nur.

## Zurück

```bash
python3 tools/einrichten zurueck ~/einrichten/2026-12-23_140904_nummer_J2.json
```

Stellt Nummer und Zählung aus der Datei wieder her. Ein alter Nullpunkt lässt sich nicht wiederholen, nur neu setzen.

## Wenn etwas nicht klappt

| Meldung | Bedeutung |
| --- | --- |
| „nicht gespeichert“ | Der Motor hat die Werte ohne Strom vergessen. Vermutlich ist seine Firmware zu alt: Dort stellt derselbe Befehl die Baudrate ein. Er verlangt dann 1 Mbit/s, das ist der Wert ab Werk und schadet nicht. |
| „Werte aus dem Betrieb“ | Seit dem Einschalten wurde der Arm freigegeben. Vielleicht hält er noch, auch wenn kein Programm mehr läuft: dann zuerst mit `arm/freigeben` und false absenken. Danach Strom aus und wieder ein. Das Programm schickt bis dahin keinen Halt, der ihn fallen ließe. |
| „ist eine Überwachung eingestellt“ | Der Motor ließe los, sobald der Bus ausfällt. Das darf er nicht ([`docs/fallsicherheit.md`](../../docs/fallsicherheit.md)). |
| „spricht schon ein anderes Programm“ | Am Bus läuft noch das Arm-Programm. |
| „war nicht stromlos“ | Der Motor hat zwischendurch nur geschwiegen, zum Beispiel weil das Datenkabel ab war. |

## Was es schreiben kann

Jede Nachricht läuft durch [`sperre.py`](sperre.py). Fragen und Halt gehen immer durch. Alles andere muss der jeweilige Schritt einzeln erlauben, und erlauben lassen sich nur fünf Dinge:

| Nachricht | Was |
| --- | --- |
| Typ 7 | CAN-Nummer 1 bis 127 |
| Typ 6 | Nullpunkt |
| Typ 18, `zero_sta` | Zählung nach dem Einschalten |
| Typ 18, `limit_torque` | Momentgrenze, höchstens der Werkswert. Nur als Probe und nie gespeichert |
| Typ 22 | Speichern |

Freigabe, Sollwert, Baudrate und Protokoll lassen sich nicht erlauben. Prüfungen probieren alle 32 Nachrichtenarten.

Die Probe mit der Momentgrenze zeigt zweierlei: Der Motor war wirklich stromlos, und er vergisst sie dabei. Daran erkennt der Wächter vor jeder Freigabe einen Stromausfall ([`docs/treiber.md`](../../docs/treiber.md), „Winkel nach dem Einschalten“).

## Grenzen

- Der Schritt `nummer` ist an einem echten RS02 bestanden, am RS00 noch nicht. **`nullpunkt` lief bisher nur an der Attrappe**, er braucht den zusammengebauten Arm.
- Woher die Befehle stammen: Die Handbücher waren beim Bau nicht direkt lesbar, nur Auszüge über die Websuche. Bau und Datenbytes der Nachrichten 6, 7 und 22 stimmen mit dem offenen Treiber `motorbridge` 0.6.1 (MIT) überein, der RobStride-Motoren ansteuert. Dass Nummer und Nullpunkt erst nach dem Speichern ohne Strom bleiben, sagen die Auszüge; das Programm verlässt sich nicht darauf, sondern prüft es.
- RS02 und RS00 unterscheidet es an der Momentgrenze ab Werk, 17 und 14 Nm. Steht dort etwas anderes, fragt es nach dem Typenschild.
- Zwei Motoren mit derselben Nummer stören sich am Bus. Meist fallen sie auf, sicher ist das nicht. Deshalb immer nur einer am Board.
- Ob der Arm wirklich in der Nullstellung hängt, kann das Programm nicht sehen.

## In einer Datei

`einrichten.pyz` enthält alles, was der Rechner am Tisch braucht, auch pyserial (BSD, siehe [`LIZENZ.pyserial.txt`](../tischtest/LIZENZ.pyserial.txt)) und die Werte aus `motoren.yaml`. Es startet mit `python3 einrichten.pyz nummer J2`. So entsteht es, im Hauptordner:

```bash
python3 tools/tischtest/packen.py einrichten.pyz
```

Ändert sich `motoren.yaml`, neu packen.

`--ja` lässt bei `nummer` und `zurueck` alle Rückfragen weg, für den Zugriff aus der Ferne. Das Netzteil muss dann schon an sein. Wann aus- und einzuschalten ist, sagt das Programm trotzdem, und wartet darauf.

## Dateien

| Datei | Inhalt |
| --- | --- |
| `__main__.py` | Auswahl, Argumente, Ergebnis |
| `schritte.py` | die vier Schritte |
| `sperre.py` | was gesendet werden darf |
| `gelenke.py` | liest Nummer, Typ, Übersetzung und Nullpunkt aus `motoren.yaml` |

Verbindung, Dialog und Leseanfragen teilt es sich mit dem Tischtest.

```bash
pytest tools/einrichten/test
```
