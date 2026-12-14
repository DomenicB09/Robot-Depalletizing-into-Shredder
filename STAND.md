# Projektstand (14.12.2026)

Diese Kopie liegt absichtlich auch auf dem Roboter-PC (`robot-piper/projekt/`), damit nichts mehr verloren geht.

| Bereich | Stand | Quelle |
|---|---|---|
| `hardware/` | aktuell (11.11. + Kamera 14.12.) | 1:1 vom Roboter-PC |
| `ros2_ws/.../config/ziel1_scene.yaml` | aktuell (echter Aufbau 11.11.) | aus der Projektdokumentation wiederhergestellt |
| `ros2_ws/.../config/stufe2_scene.yaml` | neu, vorlaeufig bis zum Einmessen | Kameramessung 14.12. |
| Simulations-/Planungscode (`scene.py`, `moveit_client.py`, `ziel1_pick_place.py`, Replay, Schablone) | Stand 02.11. | Aenderungen vom 11.11. (J6-Grenze, schraeges Greifen, kurze Bahnen, extra_boxes) muessen neu eingebaut werden |
| `kalibrierung/` | Marker-PDF + `marker_config.json` | neu 14.12. |

Messung 14.12. (D435IF, `tools/kamera/messung_20261214_info.json`): Kamera 0,734 m ueber dem Brett,
1,6 Grad neben senkrecht; Brett ca. 0,81 x 0,40 m, Oberkante 23 mm ueber Roboterplatte; Wuerfel 2,5 cm.
