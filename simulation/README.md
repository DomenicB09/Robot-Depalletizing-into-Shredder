# MuJoCo-Simulation und exakte Kollisionsprüfung

Modell: AgileX PiPER aus MuJoCo Menagerie (aus dem offiziellen AgileX-URDF abgeleitet, MIT-Lizenz).
Einmalig: `pip install -r ../requirements-sim.txt` und `python setup_models.py`.

| Datei | Zweck |
|---|---|
| `collide.py` | Mindestabstände zwischen den Gliedern und zum Boden (FCL auf exakten 3D-Netzen) |
| `check_sequence.py` | beliebige Gelenk-Abläufe schrittweise prüfen (z. B. Motortest) |
| `ziel1_replay.py` | MoveIt-Protokoll von Ziel 1 nachprüfen (Arm, Palette, Behälter, Würfel) und als Video rendern |
| `render_video.py` | Video des Motortests |
| `tests/` | Validierung am realen Anschlag vom 27.10. und Absicherung des Motortests |

Unter Windows ohne Bildschirm-Probleme lauffähig; unter Linux ohne Bildschirm wird automatisch OSMesa genutzt
(`sudo apt install libosmesa6`).
