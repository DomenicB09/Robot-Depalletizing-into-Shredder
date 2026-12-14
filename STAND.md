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

## Stufe 2 (14.12.2026, abends)
- Einmessen Kamera <-> Roboter: 2 Durchgaenge, 23 Posen, seitlich ca. 2 mm (max. 5 mm), `kalibrierung/ergebnisse/`.
- `hardware/stufe2.py` + `stufe2_core.py`: Wuerfel per Farbe + Tiefe finden, Lage/Drehung im Roboter-KS,
  senkrecht oder bis 10-20 Grad gekippt greifen, links (J1 +90) fallen lassen. Jede Bahn gegen die gemessene Brettebene geprueft.
- Erster echter Lauf: rot (senkrecht), gelb und gruen (10 Grad gekippt) gegriffen und abgelegt, 3 von 3;
  blau bei 50 cm ausserhalb der sicheren Reichweite und korrekt uebersprungen.

## Meilenstein 3, Testreihe (14.12.2026, 20 Uhr)
- 4 Laeufe x 8 Wuerfel, 16 Grad/s: 32 von 32 gegriffen und abgelegt (95-%-Bereich 89-100 %), 27 s je Wuerfel.
- Auswertung: `ergebnisse/m3_testreihe_20261214/auswertung_testreihe_20261214.md`.
- Optimierung: Planung 10-20x schneller (analytische Jacobi-Matrix), nur naechster Wuerfel geplant, Bild aus der Ablagepose.

## Meilenstein 4 und Repo-Stand (14.12.2026, 21 Uhr)
- Meilensteine 1-4 zusammengefasst in `docs/MEILENSTEINE.md`, Protokolle unter `ergebnisse/m1_...`, `m3_...`, `m4_...`.
- Bekannt: `hardware/tests/test_ziel1_hardware.py` (7 Tests) ist fuer die alte Version vom 02.11. geschrieben und schlaegt
  gegen den Player vom 11.11. fehl (`load_plan` gibt es nicht mehr). Die uebrigen 19 Hardware-Tests laufen.
