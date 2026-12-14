# Ziel 1 – Fester Ablauf (Simulation)

**Abnahmekriterium laut Roadmap:** 10 Objekte nacheinander ohne Kollision und ohne Eingreifen entsorgt.
**Ergebnis Simulation (28.10.2026, nach Korrektur der Greiferausrichtung):** erfüllt – 10/10 Würfel,
0 Kollisionen, alle Griffe senkrecht und mit Backen parallel zu den Würfelflächen (< 2°), in 3 Läufen
hintereinander, je ca. 2 Minuten (ca. 12–13 s pro Würfel bei 30 % Geschwindigkeit).
**Echter Arm (11.11.2026):** 4 Läufe à 10 Würfel vollständig gefahren, siehe [Laufberichte](../ergebnisse/m1_fester_ablauf/README.md).

## Aufbau

- **Planung:** MoveIt 2 (OMPL, RRTConnect) mit der offiziellen AgileX-Konfiguration `piper_with_gripper_moveit`,
  simulierte Controller (`mock_components`) – dieselben Schnittstellen wie später am echten Arm.
- **Szene** (`ros2_ws/src/piper_depal/config/ziel1_scene.yaml`): Brett, Palette (16 × 30 × 4 cm),
  oben offener Behälter (18 × 18 × 20 cm), 10 Würfel à 4 cm. **Maße sind Platzhalter** – am realen Aufbau messen.
- **Ablauf je Würfel:** über den Würfel (frei geplant) → Greifer auf → senkrecht absenken (Gerade) →
  greifen → Würfel als Teil des Arms anhängen → senkrecht anheben → zum Behälter (frei geplant,
  Würfel wird mitgeprüft) → loslassen.

## Doppelte Kollisionsprüfung

1. **MoveIt** prüft jede Bahn vor der Ausführung und verwirft kollidierende Bahnen; nach der Ausführung
   prüft unser Knoten jeden zweiten Bahnpunkt nochmals über `/check_state_validity`.
2. **Unabhängige Nachprüfung** (`simulation/ziel1_replay.py`): alle gefahrenen Gelenkbahnen werden im
   MuJoCo-Modell mit den exakten 3D-Netzen nachgespielt. Dieses Modell wurde vorher am echten Arm
   validiert (Anschlag Gelenk 5 vom 27.10. auf ca. 2° genau vorhergesagt).

Die Nachprüfung misst außerdem an jedem Greifpunkt die Neigung des Greifers zur Senkrechten und den
Winkel der Backen zu den Würfelflächen (Grenze 2°).

Ergebnis Nachprüfung: 43 Bahnen, keine Kollision, engste Stelle ca. 10 mm; 10 Griffe, Neigung 0,0°, Backen 0,0° zur Würfelfläche.

## Erkenntnisse (wichtig für den realen Aufbau und das Paper)

| Befund | Folge |
|---|---|
| Gelenk 5 kippt nur ±70°. Senkrecht von oben greifen geht nur, wenn link6 tiefer als ca. 22 cm liegt und das Objekt höchstens ca. 33 cm von der Armachse entfernt ist. | Palette nah am Arm und flach; Anfahrhöhe über dem Würfel nur 4 cm |
| Über dem Behälter (Oberkante 20 cm) ist senkrecht nach unten nicht erreichbar. | Abwurf mit geneigtem Greifer (60°), wird automatisch gewählt |
| Offene Backen (70 mm) streifen Nachbarwürfel bei 6 cm Reihenabstand. | Reihenabstand 8 cm, Öffnung 60 mm |
| Die unabhängige Nachprüfung fand Kontakt der Fingerspitzen mit der Palette, den MoveIt (vereinfachte Kollisionskörper) nicht sah. | Greifhöhe 12 mm über Würfelmitte → jetzt ≥ 11 mm Abstand |
| Greiferbacke kam der Behälterwand auf 2–4 mm nahe. | Behälterwände in der Planung um 1 cm aufgedickt → jetzt ≥ 9,5 mm |
| Greifer war radial zum Arm ausgerichtet, nicht zu den Würfelkanten: Backen bis 35° schräg (im Video entdeckt, 28.10.). Die Kollisionsprüfung hatte das nicht erfasst, weil dabei nichts kollidiert. | Backen schließen jetzt senkrecht zu einer Würfelfläche (von 4 Lagen die mit der kleinsten Drehung an Gelenk 6); neue Prüfung der Greifausrichtung in Test und Nachprüfung; Würfel dürfen per `yaw_deg` gedreht liegen |
| **Echter Arm, 02.11.:** Gelenk 6 blockiert bei ca. −97° (Kollisions-/Blockierschutz, Motor schaltet ab), obwohl das SDK ±120° erlaubt. Die alte Greiferwahl brauchte J6 = −112° beim Anfahren von Würfel 0. | Backenlage so gewählt, dass \|J6\| ≤ 45° beim Greifen, über dem Behälter J6 ≈ 0; Planer mit Pfadgrenze \|J6\| ≤ 90°, Prüfung nach jeder Bahn; Hardware-Skript verweigert Bahnen mit \|J6\| > 90° |
| OMPL ist zufallsbasiert; selten verwirft MoveIt eine Bahn (Würfel streift Behälterrand). | Neu planen, notfalls Umweg über Ausgangspose |

## Ausführen

```bash
ros2 launch piper_depal ziel1_sim.launch.py              # mit RViz
ros2 launch piper_depal ziel1_sim.launch.py cubes:=3     # nur 3 Würfel
tools/run_ziel1_sim.sh                                   # Test inkl. Nachprüfung, Ergebnis in results/
python simulation/ziel1_replay.py results/<lauf>/ziel1_report.json --video ziel1.mp4
```

## Nächste Schritte zu Ziel 1 am echten Arm

1. Realen Aufbau vermessen und `ziel1_scene.yaml` anpassen, Simulation erneut laufen lassen.
2. CAN-Bus stabil (0 Fehlerframes), AgileX-Treiber unter Linux in Betrieb nehmen (`docs/SETUP_ROS2.md`).
3. Gleiches Programm gegen den echten Treiber statt `mock_components`, zuerst mit 10 % Geschwindigkeit und 1 Würfel.

## Am echten Arm (Windows, ohne ROS)

Der Arm wird über `hardware/ziel1_hardware.py` angesteuert. Es plant nicht neu, sondern fährt die
Gelenkbahnen eines bestandenen Simulationslaufs (`hardware/ziel1_trajectories.json` = `ziel1_report.json`)
langsam nach (Standard 10 °/s). Greifer: auf 60 mm, zu 36 mm.

- `START_ZIEL1_TEST.cmd`: 1 Würfel (`--cubes N` für mehr)
- `ZIEL1_RUECKWEG.cmd`: nach einem Abbruch Fehler quittieren, Bahn rückwärts zur Ausgangspose, auf Null
- Offline-Vorschau ohne Hardware: `python ziel1_hardware.py --cubes 10`
- Protokolle: `reports-history/*-ziel1.json`

## Realen Aufbau an die Simulation anpassen

| Teil | Maß in der Simulation | Hinweis |
|---|---|---|
| Würfel | 4 × 4 × 4 cm, 10 Stück | z. B. Holzwürfel 4 cm; Greifer öffnet 60 mm → ±1 cm Spiel beim Positionieren |
| Palette | 16 × 30 cm, 4 cm hoch | Brett/MDF-Block; Höhe auf ±5 mm einhalten (Fingerspitzen haben ca. 11 mm Luft) |
| Behälter | innen 18 × 18 cm, 20 cm hoch, oben offen, Wand ca. 6 mm | z. B. Karton; steht in der Simulation auf Höhe der Brettoberkante |
| Würfelraster | Reihen 8 cm, Spalten 5,5 cm Mittenabstand | ergibt sich aus der Schablone |

Positionierung über die 1:1-Schablone (`docs/schablone_ziel1_1zu1.pdf` für Plotter/Copyshop,
`docs/schablone_ziel1_A4.pdf` zum Kleben aus A4-Seiten), erzeugt mit `python tools/make_template.py`:

1. Arm in Nullstellung. Kreuz der Schablone unter die Achse von Gelenk 1 (Mitte des runden Drehtellers),
   roten Pfeil in Richtung des Greifers ausrichten, Schablone festkleben.
2. Palette, Würfel und Behälter auf ihre Umrisse stellen.
3. Prüfbalken nachmessen (10,0 cm), sonst wurde skaliert gedruckt.

Ändert ihr Maße in `ziel1_scene.yaml`, Schablone neu erzeugen und `tools/run_ziel1_sim.sh` erneut laufen lassen.
