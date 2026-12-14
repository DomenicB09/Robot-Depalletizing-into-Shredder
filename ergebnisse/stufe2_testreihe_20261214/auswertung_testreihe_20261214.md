# Stufe 2 / Meilenstein 3: Auswertung der Testreihe (14.12.2026)

Aufbau: RealSense D435IF 0,76 m über dem Brett, eingemessen (seitlich ca. 2 mm, max. 5 mm). 2,5-cm-Schaumstoffwürfel,
8 je Lauf, von Hand verteilt und verdreht. Arm 16 Grad/s, MOVE_J 48 %, Greiferzeit 0,8 s. Ablage: links fallen lassen (J1 +90 Grad).
Erfolg = Greifer bleibt am Würfel stehen (statt auf 18 mm zu schließen) **und** der Würfel fehlt auf dem nächsten Kamerabild.

## Ergebnis

| Lauf | Erfolgreich | Laufzeit |
|---|---|---|
| 1 | 8 / 8 | 220 s |
| 2 | 8 / 8 | 226 s |
| 3 | 8 / 8 | 221 s |
| 4 | 8 / 8 | 215 s |
| **gesamt** | **32 / 32** | 882 s |

- Erfolgsquote 32/32 = 100 %, 95-%-Vertrauensbereich (Wilson) 89 bis 100 %. Mit 32 Versuchen lässt sich also nur sagen, dass die Quote sehr wahrscheinlich über ca. 89 % liegt.
- Zeit je Würfel 27.4 s im Mittel (22 bis 31 s), davon Kamera + Erkennung + Planung 1 bis 2 s.
  Senkrecht gegriffen (11x): 25.8 s, mit 10 Grad gekipptem Greifer (21x): 28.2 s.
- Abstand der Würfel zur Drehachse 19 bis 44 cm, Verdrehung 0 bis 43 Grad (9 Würfel mit 30 Grad oder mehr).
- Greiferbreite beim Zugreifen 26.6 ± 0.6 mm (Würfel 25 mm; Schaumstoff, keine Messung der Würfelgröße).
- Nachbarn: engstes Paar 5,5 cm (Lauf 4); der Fall "Finger würden Nachbarn treffen" kam nicht vor.

## Beobachtungen und Grenzen
- Lauf 4: Ein abgeworfener Würfel ist zurück an den Rand des Kamerabilds gesprungen (x 30 / y 41 cm) und wurde korrekt als "nicht erreichbar" erkannt. Mit dem Behälter als Ziel entfällt das.
- Lauf 4: Nach dem letzten Würfel brach das Programm ab, bevor der Arm zurückfuhr (Programmfehler nach Umbau, behoben; der Arm hielt still).
- Nicht getestet: Würfel enger als ca. 4 cm, Würfel außerhalb des Greifbereichs (siehe Greifbereich-Bild), andere Objektformen (Meilenstein 4).
- Vorversuch mit langsamer Planung (45 s Wartezeit je Würfel) separat in testreihe_vorlauf/, 3 von 3 erfolgreich, nicht mitgezählt.
