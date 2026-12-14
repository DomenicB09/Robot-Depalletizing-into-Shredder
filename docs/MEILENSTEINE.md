# Meilensteine 1–4: Stand 14.12.2026

Gliederung und Abnahmekriterien stammen aus unserer Roadmap vom 16.10.2026 („Target Vision and Roadmap“).
Für jeden Meilenstein steht hier, was gebaut wurde, was gemessen wurde und wo die Grenzen liegen.

| # | Meilenstein (Roadmap) | Kriterium laut Roadmap | Ergebnis | Status |
|---|---|---|---|---|
| 1 | Fester Ablauf (Fixed sequence) | 10 Teile hintereinander ohne Anstoßen und ohne Eingreifen entsorgt | Simulation: 10/10, 0 Kollisionen, 3 Läufe. Echter Arm: 4 Läufe mit je 10 Würfeln vollständig gefahren (11.11.) | erfüllt |
| 2 | Kamera einrichten (Camera setup) | Roboter trifft eine von der Kamera gemeldete Position auf ca. 1 cm | seitlich im Median 2,2 mm, maximal 5,1 mm (Kreuzvalidierung über 23 Posen) | erfüllt |
| 3 | Ein Teil erkennen (Detect a single object) | Teil an 10 zufälligen Stellen zuverlässig gegriffen | 32 von 32 Würfeln in 4 Läufen, zufällig verteilt und verdreht | erfüllt |
| 4 | Viele Teile, verschiedene Formen (Multiple objects) | Palette mit gemischten Teilen wird komplett abgeräumt | alle Teile im Greifbereich gegriffen (Lauf 1: 6/6, Lauf 2: 2/2); ein Klotz hinten außer Reichweite | weitgehend erfüllt |

Meilenstein 5 (Erfolg prüfen mit zweiter Kamera am Behälter) und 6 (Erweiterungen) sind noch offen.

## Aufbau

- Arm: AgileX PiPER mit Parallelgreifer (max. 70 mm), angesteuert über CAN vom Windows-PC (`hardware/`).
- Kamera: Intel RealSense D435IF, ca. 0,76 m über dem Brett, fest montiert (Farb- und Tiefenbild).
- Arbeitsfläche: Holzbrett vor dem Arm; 4 AprilTags (ID 10–13) auf der Grundplatte als Bezug, 1 AprilTag am Greifer zum Einmessen.
- Ablage: derzeit links neben dem Arm fallen lassen (Gelenk 1 +90°). Der Behälter folgt mit Meilenstein 5.

## Meilenstein 1: Fester Ablauf

**Was:** Arbeitszelle in ROS 2 + MoveIt 2 nachgebaut, 10 Würfel an festen Positionen, kollisionsfreie Bahnen, unabhängige
Nachprüfung mit den exakten 3D-Netzen in MuJoCo. Die fertig geplanten Bahnen fährt am echten Arm ein Abspielprogramm
ohne ROS (`hardware/ziel1_hardware.py`).

**Ergebnis:** Simulation 10/10 Würfel, 0 Kollisionen, 3 Läufe in Folge ([docs/ZIEL1.md](ZIEL1.md)).
Am echten Arm 4 vollständige Läufe à 10 Würfel, zuletzt 130 s je Lauf ([Laufberichte](../ergebnisse/m1_fester_ablauf/README.md)).

**Grenze:** Damals noch ohne Greifkontrolle; dass jeder Würfel im Behälter landete, steht nicht im Bericht.

**Starten:** Simulation `tools/run_ziel1_sim.sh`; echter Arm `hardware/START_ZIEL1_TEST.cmd` (1 Würfel) bzw. `START_ZIEL1_ALLE.cmd`.

## Meilenstein 2: Kamera einrichten

**Was:** Einmessen Kamera ↔ Roboter. Der Arm fährt 28 Posen an, die Kamera sieht dabei den Tag am Greifer und die
4 Bezugstags. Ausgewertet wird mit einem Ausgleich über alle Bildpunkte (robust gegen Ausreißer); dabei werden auch
kleine Nullpunktfehler von Gelenk 2 und 3 mitgeschätzt (−1,1° und +2,6°). Die Tiefe der Grundplatte geht als
zusätzliche Bedingung ein, damit die Kameraneigung stimmt.

**Ergebnis** (`kalibrierung/ergebnisse/kamera_kalibrierung.json`): 23 auswertbare Posen aus 2 Durchgängen,
Rückprojektionsfehler 3,45 px. Kreuzvalidierung (jede Pose einmal weggelassen): seitlicher Fehler im Median 2,2 mm, maximal 5,1 mm.
Höhe der Grundplatte +2,1 ± 3,8 mm. Greifbereich danach: [docs/bilder/m3_greifbereich.jpg](bilder/m3_greifbereich.jpg).

**Grenze:** Höhenfehler etwa ±4 mm, also schlechter als seitlich. Bei flachen Teilen (unter 18 mm) zählt das, siehe Meilenstein 4.

**Starten:** `kalibrierung_aufnahme.py --execute` (über Fernstart-Job `kalibrierung`), Auswertung `kalibrierung/werkzeuge/kalibrierung_auswerten.py`.

## Meilenstein 3: Ein Teil erkennen

**Was:** `hardware/stufe2.py` + `stufe2_core.py`. Würfel werden über Farbe und Tiefe gefunden, die Oberseite wird in
Roboterkoordinaten umgerechnet (Lage und Drehung). Für jeden Würfel wird ein Griff gesucht: senkrecht oder bis 40° gekippt,
jede Bahn geprüft gegen die gemessene Brettebene und gegen Nachbarwürfel (Fingerfläche gegen Nachbarumriss).
Nach jedem Würfel neues Kamerabild; wird ein Würfel verfehlt, wird er neu erkannt und noch einmal versucht.

![Erkannte Würfel](bilder/m3_wuerfel_erkannt.jpg)

**Ergebnis:** 32 von 32 Würfeln in 4 Läufen à 8, 27 s je Würfel, davon 1–2 s Kamera und Planung
(95-%-Bereich der Erfolgsquote 89–100 %). Details: [Auswertung](../ergebnisse/m3_testreihe_20261214/auswertung_testreihe_20261214.md).

**Grenze:** Würfel enger als ca. 4 cm nicht getestet; Greifbereich nach hinten begrenzt (senkrecht bis ca. 30 cm, gekippt bis ca. 40 cm vor der Achse).

**Starten:** `START_STUFE2.cmd` bzw. Fernstart-Jobs `stufe2_vorschau`, `stufe2_1`, `stufe2_alle`, `stufe2_test`.

## Meilenstein 4: Viele Teile, verschiedene Formen

**Was:** `hardware/objekte.py` erkennt Teile unabhängig von der Farbe über die Höhe über der gemessenen Brettebene
(Länge, Breite, Höhe, Drehung, Form „lang“/„rund“/„kompakt“). Zerfallene Teile (z. B. Klebebandrolle als zwei Ringhälften)
werden zusammengefasst. Der Griff richtet sich nach dem Teil: Öffnung = Breite + 25 mm (max. 70 mm), Greifhöhe nach Teilhöhe,
flache Teile mit nur 4 mm Abstand zum Brett. Teile über 66 mm Breite oder über 15 cm Höhe werden nicht gegriffen.
Ist etwas höher als 16 cm im Bild (z. B. eine Person), wartet das Programm bis zu 60 s, statt zu greifen.

![Erkannte Objekte](bilder/m4_objekte_erkannt.jpg)

**Ergebnis** ([Lauf 1](../ergebnisse/m4_testreihe_20261214/lauf_1.md), [Lauf 2](../ergebnisse/m4_testreihe_20261214/lauf_2.md)):

- Lauf 1: 6 von 6 echten Teilen gegriffen und abgelegt (rund, lang, kompakt, bis 30° gekippt).
  2 Fehlgriffe gingen auf eine Person im Kamerabild zurück; danach wurden Höhengrenze und Wartefunktion eingebaut.
- Lauf 2 (nach Erweiterung auf 70 mm Öffnung und flache Teile): Klebebandrolle (47 × 40 × 16 mm) und Korkplatte
  (119 × 64 × 34 mm) gegriffen und abgelegt. Ein Fehlgriff: Jemand wollte die zurückgesprungene Korkplatte fangen,
  die Hand wurde als Objekt erkannt.
- Nicht gegriffen: ein Klotz bei 40 cm vor / 22 cm neben der Achse, außerhalb der Reichweite (auch gekippt).

**Grenzen und offene Punkte:**

- „Komplett abräumen“ ist nur für Teile im Greifbereich erfüllt. Teile ganz hinten muss man nach vorn legen oder das Brett näher schieben.
- **Sicherheit:** Eine Hand, die niedriger als 16 cm über dem Brett ist, gilt als Objekt, und der Arm fährt dorthin.
  Die Kamera ist keine Schutzeinrichtung: Während eines Laufs greift niemand in den Arbeitsbereich.
- Die Ablage links liegt zu nah am Arbeitsbereich (Teile springen zurück). Abhilfe: Behälter (Meilenstein 5) oder Ablage weiter hinten.
- Flache Teile (10–18 mm) werden mit 4 mm Abstand zum Brett gegriffen; das verträgt nur wenige Millimeter Höhenfehler.

**Starten:** Fernstart-Jobs `m4_vorschau` (nur Bild) und `m4_test` (Testlauf mit Protokoll).

## Wie die Tests laufen

Ein Lauf schreibt selbst ein Protokoll (`--testreihe`): je Versuch Teil, Lage, Kippwinkel, gemessene Greiferbreite,
Ergebnis und das Kamerabild danach. „Abgelegt“ heißt: Der Greifer blieb am Teil stehen (statt ganz zu schließen) **und**
das Teil fehlt auf dem nächsten Kamerabild. Rohdaten jedes Laufs liegen unter `berichte/` im jeweiligen Ergebnisordner.
