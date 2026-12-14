# PiPER – Entwicklungsarbeitsplatz

Dieser Arbeitsbereich enthält den Diagnosecode, die gespeicherten Messungen und
den Quellcode des installierten AgileX-Python-SDKs. Er ist mit der vorhandenen
Python-Umgebung und dem VS-Code-Debugger eingerichtet.

## Aktueller Stand: Nullstellung erreicht (27.10.2026, ca. 17:36 Uhr)

Mit `go_zero.py` (Laborversion, siehe NULLFAHRT.md) in drei Laeufen:
1. Teach-Modus per Reset (0x150) verlassen; Arm sackte ab (J2 -2,3 Grad, J5 24 Grad, J6 18 Grad), Skript stoppte.
2. Motoren freigegeben, CAN/MOVE_J aktiv, J1-J4 auf 0; Abbruch nach 6 s durch USB-Sende-Timeout.
3. Mit Sende-Wiederholung und 10-Hz-Takt: J5/J6 auf 0. Ergebnis **[0, 0, 0, 0, 0, 0] Grad**.

Der Arm steht jetzt in CAN-Steuerung / MOVE_J, Motoren aktiv, Geschwindigkeit 10 %.
Motorgrenzen (0x472) antworten weiterhin nicht; es gelten die SDK-Grenzen.
Protokolle: `reports-history/*-go-zero.json`.

## Vorbereitete manuelle Nullfahrt

**Zuerst [NULLFAHRT.md](NULLFAHRT.md) lesen.** Seit 27.10. startet `START_NULLFAHRT.cmd` die Laborversion [go_zero.py](go_zero.py) mit gelockerten Pruefungen. Manueller Starter:
[START_NULLFAHRT.cmd](START_NULLFAHRT.cmd), Code:
[go_zero_guarded.py](go_zero_guarded.py). Ohne `--execute` zeigt das Skript
nur eine Offline-Vorschau. Es wurde vom Assistenten nicht am Arm ausgeführt.
Sechs Offline-Tests einschließlich eines simulierten vollständigen Ablaufs und
SDK-Paketvergleichs bestehen; das ist keine physische Validierung.

Der letzte bekannte Teach-Modus und die fehlenden Motorgrenzantworten verhindern
weiterhin einen realen Start. Das Werkzeug übernimmt keinen Teach→CAN-Wechsel,
keine Motorfreigabe, keinen Reset und keine Neukalibrierung. Die dafür notwendige
lokale Inbetriebnahme bleibt offen.

## Aktueller Befund

**Letzte Prüfungen: 27.10.2026, ca. 16:19–16:20 Uhr (Europe/Berlin). Gespeicherte Messungen, kein Live-Status.**

| Merkmal | Ergebnis |
| --- | --- |
| Modell / Verbindung | AgileX PiPER / candleLight USB-CAN, 1 Mbit/s |
| Firmware / Hardware | S-V1.6-5 / H-V1.2-1 |
| PC-Verbindung | CAN-Empfang und Firmwareabfrage erfolgreich |
| Roboterstatus | TEACHING_MODE, NORMAL |
| Fehler | 0; früherer Kommunikationsfehler an Gelenk 6 aktuell nicht gemeldet |
| Motor 6 | Rückmeldungen vorhanden: 23,0 V, Motortemperatur 24 °C, Treiber 35 °C |
| Empfangstest | 29.706 CAN-Nachrichten in 10 Sekunden, keine CAN-Fehlerframes |
| Motortreiber | Alle sechs melden bereits aktivierte Treiber |
| Software-Reset vom 26.10. | Historischer Bericht; damals blieb der Fehler bestehen |

Die Firmwareabfrage empfing 2.002 Statusframes ohne Fehlercode. Anschließend
bestätigte der SDK-Empfangstest NORMAL und Fehlercode 0. Die Ursache für das
Verschwinden des Fehlers ist nicht festgestellt. Es wurden bei diesen Prüfungen
keine Motorfreigabe, Bewegung, Modusumschaltung oder Reset gesendet.
Ein erfolgreicher Bewegungstest steht noch aus.

### Bewegungsprüfung am 27.10., ca. 16:24 Uhr

Die Prüfung vor dem angeforderten Bewegungstest hat die Bewegung angehalten:
Gelenk 6 meldet **124,705°**, außerhalb der installierten SDK-Grenze von etwa
**−120° bis +120°**. Die anderen Winkel lagen bei −4,024°, 63,197°,
−125,537°, 27,133° und −44,775°. Der Roboter meldet weiterhin NORMAL,
Fehlercode 0 und TEACHING_MODE. Auf die sechs Leseabfragen der gespeicherten
Motorgrenzen (0x472) wurde im Messfenster keine 0x473-Antwort empfangen.
Damit sind die tatsächlichen konfigurierten Grenzen nicht bestätigt.

**Keine Bewegungs-, Freigabe-, Reset- oder Grenzwertänderungsbefehle gesendet.**
Vor einer Testbewegung muss die Abweichung an Gelenk 6 geklärt und eine gültige
Ausgangsposition hergestellt werden. Die SDK-Grenze wird nicht erweitert,
um diese Prüfung zu umgehen.

Prüfcode: [check_motion_limits.py](check_motion_limits.py).
Messdaten: [motion_preflight_report.json](motion_preflight_report.json).

### Foto und Leuchtanzeige, 27.10., ca. 16:30 Uhr

Auf dem bereitgestellten Foto ist eine grüne Leuchte am Handgelenk sichtbar;
der Nutzer berichtet Blinken. Laut AgileX Quick Start Manual V1.0, Abschnitt 2.2,
kennzeichnet grünes Blinken dort die Wiedergabe einer Teach-Trajektorie.
Ein einzelnes Foto bestätigt weder Blinktakt noch tatsächliche Bewegung.
Die erneute CAN-Abfrage meldet `02 00 00 00 00 00 00 00` (Teach-Modus,
NORMAL, Teach-Status 0), Gelenk 6 weiterhin 124,705°. Die Leuchtanzeige und
der Teach-Unterstatus sind daher noch nicht eindeutig aufeinander abgestimmt.

Der Arm ist auf ein Holzbrett geschraubt; laut Nutzer (27.10., 17:27) ist das Brett ausreichend fest.

Handbuch: https://static.generation-robots.com/media/agilex-piper-user-manual.pdf

### Erneute Bewegungsprüfung, 27.10., ca. 16:32 Uhr

Nach der Bestätigung des Nutzers wurde nochmals ausschließlich gelesen.
Status weiterhin `02 00 00 00 00 00 00 00`: TEACHING_MODE, NORMAL, Fehlercode 0.
Aktuelle Winkel in Grad: **[-8,133; 85,188; 1,759; -17,637; -51,240; 124,705]**.
Gelenk 3 liegt damit oberhalb der SDK-Obergrenze 0°, Gelenk 6 weiterhin oberhalb
von ca. 120°. Die tatsächlichen Motorgrenzen wurden erneut nicht beantwortet.
Die Vorprüfung wurde nicht bestanden; keine Bewegung und kein Moduswechsel
gesendet. Ein Fehlercode 0 allein bestätigt keine für CAN-Steuerung geeignete
Ausgangsposition oder korrekte Referenzierung.

### Aktueller Stand nach Beenden der Teach-Aufzeichnung, 27.10., ca. 16:38 Uhr

Der Nutzer bestätigt die ausgeschaltete Teach-Leuchte. Die aktuelle reine
CAN-Abfrage zeigt weiterhin TEACHING_MODE, NORMAL und Fehlercode 0.
Winkel: **[-68,043; 127,368; -97,457; -20,842; -6,711; -2,940] Grad**.
Alle sechs liegen innerhalb der SDK-Grenzen. Die Roboter-Grenzwertabfragen
bleiben unbeantwortet. Keine Bewegungsbefehle gesendet.

Vor einem Wechsel von Teach zu CAN verlangt das AgileX Quick Start Manual V1.0
auf Druckseite 7 (PDF-Seite 8), Abschnitt 2.2, die physische Nullstellung.
Diese ist aktuell nicht erreicht. Reihenfolge laut Handbuch: Nullstellung,
Teach beenden (Leuchte aus), Standby, CAN-Steuerung. Physische Nullstellung
ist keine Neukalibrierung; keine Encoder-Nullpunkte setzen oder Grenzen ändern.

### Nullstellungsprüfung, 27.10., ca. 16:40 Uhr

Nach der manuellen Positionierung: **[-2,980; 6,801; 0,254; -0,933; 6,226;
-2,887] Grad**, weiterhin Teach-Modus, NORMAL, Fehlercode 0. Insbesondere
Gelenke 2 und 5 sind noch mehrere Grad von Null entfernt. Gelenk 3 meldet
0,254° oberhalb der SDK-Obergrenze; eine zulässige Mess-/Nullstellungstoleranz
ist nicht belegt. Kein Moduswechsel oder Bewegungsbefehl gesendet.

Die ursprünglich pauschal geforderte 3°-Reserve ist nur eine Planungsreserve
für einen beidseitigen Bewegungstest, kein Herstellerkriterium für Nullstellung.
Der Prüfer weist sie nun separat aus: Null liegt bei Gelenk 2 und 3 gerade an
einer Bereichsgrenze. Echte Bereichsüberschreitungen und fehlende Antworten
auf Grenzwertabfragen bleiben gesondert gemeldet.

## Schnellstart in VS Code

1. **Strg+Umschalt+B** zeigt die gespeicherte Diagnose im Terminal, ohne Hardwarezugriff.
2. **Strg+Umschalt+D** öffnet „Ausführen und Debuggen“.
3. Oben eine Startkonfiguration auswählen und **F5** drücken:
   - **Gespeicherte Diagnose anzeigen:** offline, auch ohne Roboter nutzbar.
   - **CAN empfangen:** zehn Sekunden aktuelle Daten, normale CAN-Bestätigungen,
     keine Steuerbefehle. Speichert `connection_report.json` neu.
   - **Firmware und Status abfragen:** eine Firmwareabfrage plus zehn Sekunden
     Empfang. Speichert `diagnostic_report.json` neu.

Nur eine Hardwareabfrage gleichzeitig ausführen. Bei einem Haltepunkt im Empfangscode
kann die USB-Empfangswarteschlange überlaufen; für vollständige Aufzeichnungen den
Test ohne Haltepunkte laufen lassen. Für die Protokollanalyse eignen sich die JSON-Berichte.

## Code und Berichte

| Datei | Inhalt |
| --- | --- |
| [inspect_reports.py](inspect_reports.py) | Offline-Übersicht und Fehlerbit-Decodierung |
| [check_connection.py](check_connection.py) | Empfang und Decodierung mit dem PiPER-SDK |
| [diagnose_status.py](diagnose_status.py) | Firmwareabfrage und rohe CAN-Nachrichten |
| [diagnostic_report.json](diagnostic_report.json) | Firmware, Nachrichtenanzahl, letzte Rohdaten |
| [connection_report.json](connection_report.json) | Vom SDK decodierte Motor-/Gelenkwerte |
| [reset_report.json](reset_report.json) | Zustand vor und nach dem ausgeführten Reset |
| [README.md](README.md) | Einrichtung und Diagnoseverlauf |
| [requirements.lock.txt](requirements.lock.txt) | Exakte installierte Paketversionen |
| [reset_piper_once.py](reset_piper_once.py) | Bereits verwendetes Reset-Werkzeug; verändert den Roboterzustand |

Der Reset ist bewusst keine F5-Startkonfiguration. Er erfordert erneut einen
stabil abgestützten Arm und einen freien Bereich. Die Startkonfigurationen dienen
der Diagnose; eine Bewegungsvorlage ist noch nicht eingerichtet.

## Im SDK nachsehen

Links im Explorer steht zusätzlich **AgileX-SDK 0.6.2**. Dieser Ordner zeigt den
tatsächlich installierten Python-Quellcode als Referenz schreibgeschützt an:

- [Fehlercodes und Statusbits](.venv/Lib/site-packages/piper_sdk/piper_msgs/msg_v2/feedback/arm_feedback_status.py)
- [Decodierung der CAN-Nachrichten](.venv/Lib/site-packages/piper_sdk/protocol/protocol_v2/piper_protocol_v2.py)
- [PiPER-Schnittstelle, Firmwareabfrage und Reset](.venv/Lib/site-packages/piper_sdk/interface/piper_interface_v2.py)

Beim Debuggen der Hardwareabfragen ist `justMyCode: false` gesetzt, damit man
auch in SDK-Funktionen hineinschauen kann. Interpreter:
`.venv/Scripts/python.exe`.

## Was verfügbar ist – und was nicht

Verfügbar sind unsere Skripte, das installierte Open-Source-SDK, Paketversionen,
CAN-Statusdaten und Firmwarekennung. Ein interner Firmware-Quellcode, ein vollständiger
Speicherabzug oder interne Hardware-Serviceprotokolle des Roboters liegen uns nicht vor.
Die CAN-Daten zeigen den Fehler, aber nicht eindeutig seine elektrische Ursache.

## Zusammenarbeit

Der Assistent kann direkt auf diesen Projektordner, den Code und die Berichte zugreifen
und Diagnosen über die vorhandenen Kommandozeilenwerkzeuge ausführen.
Für diesen Arbeitsablauf ist kein zusätzlicher MCP-Server nötig; es wurde keiner
eingerichtet. VS Code dient dir als sichtbarer Editor und Debugger.

Arbeitsbereich erneut öffnen: [PiPER.code-workspace](PiPER.code-workspace).
