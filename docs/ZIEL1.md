# Ziel 1 – Fester Ablauf (Simulation)

**Abnahmekriterium laut Roadmap:** 10 Objekte nacheinander ohne Kollision und ohne Eingreifen entsorgt.
**Ergebnis Simulation (28.10.2026):** erfüllt – 10/10 Würfel, 0 Kollisionen, in 3 Läufen hintereinander,
je ca. 2 Minuten (ca. 11–12 s pro Würfel bei 30 % Geschwindigkeit). Am echten Arm noch offen.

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

Ergebnis Nachprüfung: 42 Bahnen, keine Kollision, engste Stelle ca. 10 mm (Greiferbacke ↔ Behälterwand beim Anfahren).

## Erkenntnisse (wichtig für den realen Aufbau und das Paper)

| Befund | Folge |
|---|---|
| Gelenk 5 kippt nur ±70°. Senkrecht von oben greifen geht nur, wenn link6 tiefer als ca. 22 cm liegt und das Objekt höchstens ca. 33 cm von der Armachse entfernt ist. | Palette nah am Arm und flach; Anfahrhöhe über dem Würfel nur 4 cm |
| Über dem Behälter (Oberkante 20 cm) ist senkrecht nach unten nicht erreichbar. | Abwurf mit geneigtem Greifer (60°), wird automatisch gewählt |
| Offene Backen (70 mm) streifen Nachbarwürfel bei 6 cm Reihenabstand. | Reihenabstand 8 cm, Öffnung 60 mm |
| Die unabhängige Nachprüfung fand Kontakt der Fingerspitzen mit der Palette, den MoveIt (vereinfachte Kollisionskörper) nicht sah. | Greifhöhe 12 mm über Würfelmitte → jetzt ≥ 11 mm Abstand |
| Greiferbacke kam der Behälterwand auf 2–4 mm nahe. | Behälterwände in der Planung um 1 cm aufgedickt → jetzt ≥ 9,5 mm |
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
