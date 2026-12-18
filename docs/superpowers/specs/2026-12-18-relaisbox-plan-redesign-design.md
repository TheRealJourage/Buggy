# Relaisbox-Verkabelungsplan – Neudesign (Spezifikation)

Stand 2026-12-18 · Design mit dem User abgestimmt (Teile 1–3 bestätigt) · Inhalt der Stecker = Vorschlag Claude

## Ziel

Der Plan `viewer/relaisbox-plan.html` ([dev.home/v/buggy/relaisbox-plan.html](http://dev.home/v/buggy/relaisbox-plan.html))
wird so umgebaut, dass der User die Relaisbox danach nachbauen kann: große zoombare Zeichnung, Kabelstränge mit
Abzweigen, Stecker mit Stift/Buchse, Aderfarben, Crimpliste je Stecker, Aderliste mit Längen.
Genutzt wird er am PC (Maus). Kein Handy-Layout, keine Einkaufsliste, keine Bau-Reihenfolge außer zwingenden Hinweisen.

## Teil 1 – Darstellung

- URL bleibt `relaisbox-plan.html`. Links Zeichnung (~70 % Breite), rechts Detailspalte.
- Zeichnung: Box in mm-Koordinaten wie heute (Draufsicht, Heck oben, `box` im JSON). Verschieben mit Ziehen,
  Zoom mit Mausrad (um den Mauszeiger), Taste „Alles“ setzt die Ansicht zurück.
- Drei Detailstufen nach Zoomfaktor `z` (Grenzen im Code als Konstanten, Startwerte 1,8 und 4):
  1. `z < 1,8` Übersicht: Bauteile als Blöcke, Stränge als dicke graue Linien mit Etikett „S3 · 11 Adern“,
     Abzweige als Punkte, Stecker als kleine Rechtecke mit Namen.
  2. `1,8 ≤ z < 4` Mittel: Stecker mit Pin-Nummern und Symbol Stift/Buchse, Strang-Etikett mit Querschnitten.
  3. `z ≥ 4` Nah: Stränge fächern in Einzeladern auf, Echtfarbe (`color`), zweifarbig gestreift (`stripeColor`),
     bis zum Pin; am Pin Signalname.
- Klick in der Zeichnung füllt die rechte Spalte:
  - **Stecker** → Crimpliste: Pin, Signal, Farbe (deutscher Name + Farbmuster + Kürzel IEC 60757), Querschnitt,
    Kontakt Stift/Buchse, Gegenseite (Stecker/Pin), Status.
  - **Strang (Segment)** → Aderliste: Ader, von (Bauteil/Pin), bis, Farbe, Querschnitt, Länge.
  - **Pin** → Kette bis zum Verbraucher (vorhandenes `trace()`).
  - **Bauteil** → seine Stecker, Notiz, zwingende Reihenfolge-Hinweise (Feld `buildNote` im JSON, z. B. „Bolzen vor dem Lackieren schweißen“).
- Status-Farben wie heute: gebaut · festgelegt · Plan User · Vorschlag · offen.
- Bleibt erhalten: Tabelle Relais/Kanal/Sicherung, Abschnitt „Prüfungen und Entscheidungen“ (E1–E27 + automatische Prüfung).
- Druck: Crimpliste und Aderliste per Druck-CSS druckbar (eine Tabelle je Seite). Zeichnung nicht druckoptimiert.

## Teil 2 – Stecker am Steg (Inhalt, Vorschlag Claude)

Trennstelle = innerer Längssteg zwischen Steuerseite und Lastseite (User 2026-12-18, „Spritzwand“).

**Module (herausnehmbar ohne Schneiden/Löten):** Nucleo + Steckplatine, Treiberplatine ULN2003, Kleinrelais
(Hilfsrelais, Parkmodus) mit Dioden, Dioden-ODER Bremslicht, kleiner 5-V-Wandler.
**Fest:** Kl.-30-Schiene, ZL180, Relaisträger mit Sockeln (Hella-Relais selbst steckbar), Sicherungen, Kl.-15-Verteiler,
Anlasser-Relais, Massebolzen, Durchführungen.

Regeln:
1. Jede Ader ≤ 1,0 mm² zwischen Modul und festem Teil geht über einen Stecker; ebenso zwischen zwei Modulen.
   2,5 mm² und 16 mm² ohne Stecker (geschraubt) (User 2026-12-18).
2. Am Steg DT (Bestand, verriegelnd). Die beiden geplanten 12-pol-Steuerstecker der Relaisleisten werden DT12
   (je Leiste 10 Spulen-85, Spulen-Plus, 1 Reserve bzw. Motor-Relais 86 innen). Weiterer DT (Polzahl nach Bedarf)
   für Kleinrelais, Bremslicht-ODER, Batteriemessung u. Ä.
3. Auf den Platinen JST-XH (wie gebaut J1–J6).
4. Die Seite mit Dauerplus bekommt die Buchse. Am Steg: feste Seite DT06 (Buchse), Modul-Seite DT04 (Stift).
5. Halterung der festen DT-Hälften am Steg: Kabelbinder-Halter (Hypothese), bis der User prüft, ob seine DT eine
   Flanschausführung haben.

Pinbelegung wird in Bauabschnitt 2 in `Box.harness`, `relaisbox-plan.json` und Vault `Relaisbox.md` gleichzeitig eingetragen.

## Teil 3 – Daten, Code, Prüfung

### Daten
- Quelle für Adern/Stecker/Pins bleiben die `.harness`-Dateien (`WiringDiagram/harness.design/`, Kopien in
  `viewer/downloads/`). Farbe = `color`/`stripeColor`; Querschnitt aus `identLabel` („0,5 mm2“); fehlt er → „?“.
- Stift/Buchse: `parseConnector()` aus `strang.js` wiederverwenden (Konvention „Name (eigene Seite Buchse|Stift) ↔ Gegenseite [Status]“).
  Box-Stecker, die der Konvention nicht folgen, werden in Abschnitt 2 umbenannt; bis dahin Rückfall: Wort
  „Stift“/„Buchse“ bzw. „DT04“/„DT06“ im Namen, sonst „offen“.
- `relaisbox-plan.json` neu:
  - `nodes`: `[{ id, x, y, kind: "stecker"|"abzweig"|"durchfuehrung"|"bauteil", comp?, label? }]` (mm).
  - `segments`: `[{ id, a, b, via?: [[x,y],…] }]` – Strang-Abschnitt zwischen zwei Knoten, `id` = Etikett (S1, S2 …).
  - Je `component` optional `anchor` (Knoten-ID, an dem seine Adern in den Strang gehen) und `buildNote`.
  - `rules.wireAllowanceMm` (Zugabe je Aderende, Startwert 100 mm, als Hypothese markiert).

### Weg und Länge
- Jede Ader der Box (`file === "Box"`) wird von Anker-Knoten ihres Quell-Bauteils zum Anker-Knoten des Ziel-Bauteils
  auf dem kürzesten Weg (Dijkstra, Gewicht = Segmentlänge inkl. `via`) geführt.
- Strang-Inhalt = alle Adern, deren Weg das Segment nutzt. Länge = Weglänge + Strecke (Manhattan) vom Anschlusspunkt bis zur entferntesten Ecke beider Bauteile + 2 × Zugabe, gerundet auf 10 mm, Kennzeichnung „Hypothese“ (geändert User 2026-12-18 nach Review: schlechtester Fall). Intern (beide Enden im selben Bauteil): Breite + Höhe + 2 × Zugabe; liegt das Bauteil außerhalb der Box (`side: aus`), keine Länge („außerhalb der Box“).
- Adern zu anderen Dateien (Strang/Front/Heck) enden an der Durchführung; dort Verweis auf den Strang-Viewer.

### Code
- `viewer/relaisbox-plan.js`: Modell, `trace()`, `checks()` wie heute; neue Prüfungen hier.
- `viewer/relaisbox-route.js` (neu, ohne DOM): Graph, Wege, Strang-Inhalte, Längen.
- `viewer/relaisbox-draw.js` (neu): SVG, Pan/Zoom, Detailstufen, Klick-Ereignisse.
- `viewer/relaisbox-plan.html`: Layout, Detailspalte, Tabellen, Druck-CSS.
- Keine externen Bibliotheken.

### Neue Prüfungen (`checks()`)
- Box-Ader ohne Weg → Fehler.
- Stecker ohne Stift/Buchse → offen.
- Ader ≤ 1,0 mm² zwischen Modul und festem Teil ohne Stecker dazwischen → Fehler (Regel 1). Modul-Zugehörigkeit über
  `components[].removable: true` im JSON.
- Dauerplus-Pin auf Stift-Seite → Warnung (Regel 4; Dauerplus = Netz der Kl.-30-Schiene vor Relais).

Bis Bauabschnitt 2 erledigt ist, darf der Test „keine Fehler“ die Regel-1-Fehler als bekannt ausnehmen
(Liste im Test, wird in Abschnitt 2 geleert).

### Tests (`node --test` in `viewer/`)
- Bisherige 19 Tests bleiben grün.
- Neu: jede Box-Ader hat einen Weg; Längen > 0 und ≥ Luftlinie; Summe der Strang-Inhalte konsistent mit den Wegen;
  `parseConnector`-Rückfall; Regel-1- und Regel-4-Prüfung mit je einem Positiv- und Negativbeispiel.

### Nachweis
- Playwright-Screenshots (Desktop 1400 × 900) in allen drei Zoomstufen + je ein Klick auf Stecker, Strang, Pin;
  vor „fertig“ selbst ansehen.

## Bauabschnitte

1. **Viewer neu** mit heutigen Daten (Knoten/Segmente zeichnen, Route, Darstellung, Tabellen, Prüfungen). ~5–7 h, 2 Sessions.
2. **Steg-Stecker** in `Box.harness` + JSON + Vault `Relaisbox.md` (Vorschlag Claude), bekannte Regel-1-Fehler verschwinden. ~2–3 h.

Je Abschnitt ein Commit, Zeile in `Relaisbox.md` und Session-Log `DOKUMENTATION.md`. Push durch den User am PC.

## Nicht enthalten

Einkaufsliste, Bau-Reihenfolge, Handy-Layout, Druck der Zeichnung, Änderungen an Strang-/Front-/Heck-Viewer.
