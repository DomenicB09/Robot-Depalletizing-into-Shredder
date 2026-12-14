# Applied Robotics – Thema 3: Robotic Depalletizing → Shredder

AgileX PiPER räumt eine Palette ab und wirft die Objekte in einen Behälter (Schredder-Ersatz).
Weg A: **ROS 2 Humble + MoveIt 2**, zuerst vollständig in der Simulation, danach am echten Arm.

> **Ziel (Englisch, aus der Roadmap):** A ToF camera above the pallet detects all objects on it, including their position and size,
> regardless of where they lie or how many there are. The robot grasps each object according to its size and shape, plans its
> path using the object’s dimensions and carries it to the shredder. A regular camera then verifies success.

## Stand (14.12.2026)

Übersicht mit Messwerten, Grenzen und Startbefehlen je Meilenstein: **[docs/MEILENSTEINE.md](docs/MEILENSTEINE.md)**

| Meilenstein (Roadmap) | Ergebnis | Status |
|---|---|---|
| 1. Fester Ablauf | Simulation 10/10, 0 Kollisionen; echter Arm 4 Läufe à 10 Würfel | erfüllt |
| 2. Kamera einrichten | RealSense D435IF eingemessen, seitlich 2,2 mm (max. 5,1 mm) | erfüllt |
| 3. Ein Teil erkennen | 32/32 Würfel an zufälligen Stellen gegriffen | erfüllt |
| 4. Viele Teile, verschiedene Formen | alle Teile im Greifbereich gegriffen (6/6, 2/2), Erkennung über Tiefenbild | weitgehend erfüllt |
| 5. Erfolg prüfen | – | offen |
| 6. Erweiterungen | – | offen |

![Meilenstein 4: erkannte Objekte](docs/bilder/m4_objekte_erkannt.jpg)

**Sicherheit:** Die Kamera ist keine Schutzeinrichtung. Während eines Laufs greift niemand in den Arbeitsbereich;
eine Hand unter 16 cm Höhe wird als Objekt erkannt.

## Aufbau des Repos

```
ros2_ws/src/piper_depal/      unser ROS-2-Paket (Szene, Pick-and-Place, Launch-Dateien)
ros2_ws/src/agilex/           offizielle AgileX-Pakete, per tools/fetch_agilex.sh (feste Version)
simulation/                   MuJoCo-Modell + exakte Kollisionsprüfung (3D-Netze), Videos
hardware/                     echter Arm unter Windows: Nullfahrt, Motortest, Ziel-1-Player, Kamera,
                              Meilenstein 3/4 (stufe2.py, stufe2_core.py, objekte.py), Fernstart
kalibrierung/                 Einmessen Kamera <-> Roboter: Posen, Marker-PDF, Auswertung, Ergebnisse
ergebnisse/                   Testprotokolle je Meilenstein (m1_..., m3_..., m4_...)
tools/                        fetch_agilex.sh, run_ziel1_sim.sh
docs/                         Meilensteine, Einrichtung, Ziel 1, Bilder
run_tests.py                  alle Tests mit einem Befehl
```

## Schnellstart

```bash
# einmalig (Ubuntu 22.04 / WSL2, ROS 2 Humble installiert – siehe docs/SETUP_ROS2.md)
tools/fetch_agilex.sh
cd ros2_ws && colcon build && source install/setup.bash && cd ..
pip install -r requirements-sim.txt

# Ziel 1 mit RViz ansehen
ros2 launch piper_depal ziel1_sim.launch.py

# Ziel 1 als Test (ohne Fenster, inkl. unabhängiger Nachprüfung)
tools/run_ziel1_sim.sh
```

## Tests

```bash
python run_tests.py          # offline: Hardware-Logik, Szene, Kollisionsmodell  (~1 min)
python run_tests.py --ros    # zusätzlich Ziel 1 komplett in MoveIt                (~5 min)
```

| Testgruppe | Was wird geprüft |
|---|---|
| `hardware/tests` | Nullfahrt und Motortest gegen einen simulierten Arm auf CAN-Ebene (Teach-Modus, Reset, Absacken, USB-Abbruch, Blockade, Grenzen) |
| `ros2_ws/src/piper_depal/test` | Ziel-1-Szene: Würfel auf Palette, Platz für offene Backen, Reichweite, Greiferorientierung |
| `simulation/tests` | Kollisionsmodell bildet den Anschlag vom 27.10. nach (Gelenk 5 ≈ 22° gegen Schultergehäuse); Motortest-Ablauf kollisionsfrei |
| `tools/run_ziel1_sim.sh` | 10 Würfel in MoveIt, jede gefahrene Bahn von MoveIt geprüft und zusätzlich mit exakten 3D-Netzen nachgeprüft |

Kein Test bewegt den echten Roboter.

## Echter Arm (Windows, ohne ROS)

Einmalig im Repo-Ordner: `py -m venv .venv` und `.venv\Scripts\pip install -r requirements-hardware.txt`.
Dann in `hardware/`: `BUS_DIAG.cmd` (nur lesen) → `START_NULLFAHRT.cmd` → `START_MOTORTEST.cmd`.
Vor jeder Fahrt: CAN-Bus fehlerfrei (`BUS_DIAG.cmd` meldet 0 Fehlerframes), Arbeitsbereich frei,
Netzschalter in Reichweite. Gelenk 5 nie in der Nullpose kippen (schlägt bei ca. +20° am Schultergehäuse an).
