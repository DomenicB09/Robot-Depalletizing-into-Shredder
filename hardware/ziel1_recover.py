"""Nach Abbruch von ziel1_hardware.py: Gelenkfehler quittieren und den Arm auf der
geprueften Bahn RUECKWAERTS in die Ausgangspose fahren, danach auf Null falten.

1. Haltewinkel = aktuelle Ist-Winkel senden (kein Sprung beim Wiederfreigeben).
2. Gestoerte Gelenke: Fehler loeschen (0x475 ..AE) und freigeben (0x471).
3. Naechsten Punkt der Bahn suchen (Standard: 'cube_00: anfahren'), Bahn rueckwaerts fahren.
4. Zusammenfalten auf Null.
"""
import argparse
from datetime import datetime, timezone
import json
from pathlib import Path

import go_zero as gz
import motor_test as mt
import ziel1_hardware as zh

ROOT = Path(__file__).resolve().parent


def faulty(latest):
    return [k - 0x260 for k in range(0x261, 0x267) if latest[k][5] & 0xBF or not latest[k][5] & 0x40]


def clear_and_enable(r, log):
    hold = gz.clamp_sdk(r.angles())
    bad = faulty(r.latest)
    if not bad:
        return
    log(f'Gelenk(e) {bad} gestoert/aus: Fehler loeschen und freigeben ...')
    for _ in range(3):
        r.send_target(hold)
        for j in bad:
            r.send(0x475, [j, 0x00, 0x00, 0x7F, 0xFF, 0xAE, 0x00, 0x00])   # nur Fehler loeschen
        r.read_for(0.3)
    deadline = r.clock() + 4.0
    while faulty(r.latest):
        if r.clock() > deadline:
            raise gz.StopError(f'Gelenk(e) {faulty(r.latest)} lassen sich nicht freigeben: '
                               + ', '.join(r.latest[0x260 + j].hex(' ') for j in faulty(r.latest)))
        r.send_target(hold)
        for j in faulty(r.latest):
            r.send(0x471, [j, 0x02, 0, 0, 0, 0, 0, 0])
        r.read_for(0.3)
    r.send_target(hold)
    r.read_for(0.5)
    log('Alle Gelenke freigegeben.')


def run(r, args, report, log=print):
    rep = json.loads(Path(args.trajectories).read_text(encoding='utf-8'))
    seg = next(s for s in rep['segments'] if s['segment'] == args.segment)
    pts = zh.to_millideg(seg['points_rad'])
    r.read_for(1.0)
    r.fresh()
    st = r.latest[0x2A1]
    log(f'Status {st.hex(" ")}, Ist [Grad]: ' + ', '.join(f'{a / 1000:.1f}' for a in r.angles()))
    if r.mode != 0x01:
        raise gz.StopError('Arm nicht in CAN-Steuerung. Arm festhalten, ausschalten, neu starten.')
    clear_and_enable(r, log)
    cur = gz.clamp_sdk(r.angles())
    i = min(range(len(pts)), key=lambda k: max(abs(a - b) for a, b in zip(cur, pts[k])))
    gap = max(abs(a - b) for a, b in zip(cur, pts[i])) / 1000
    log(f'Naechster Bahnpunkt {i}/{len(pts) - 1}, Abstand {gap:.1f} Grad')
    if gap > args.max_gap:
        raise gz.StopError(f'Arm {gap:.1f} Grad neben der Bahn, Rueckweg nicht sicher.')
    stats = mt.Stats()
    r.latch_faults = True
    zh.play(r, args, stats, report, f'{args.segment} rueckwaerts', [cur] + pts[i::-1], log)
    mt.move(r, args, stats, report, 'Zusammenfalten (Null)', [0, 0, 0, 0, 0, 0], log)
    report['completed'] = True
    log('Arm steht auf Null.')


def parse(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--segment', default='cube_00: anfahren')
    ap.add_argument('--trajectories', default=str(zh.TRAJ))
    ap.add_argument('--vel', type=float, default=8.0)
    ap.add_argument('--speed', type=int, default=30)
    ap.add_argument('--max-tracking', type=float, default=8.0)
    ap.add_argument('--tolerance', type=float, default=1.0)
    ap.add_argument('--start-tol', type=float, default=4.0)
    ap.add_argument('--max-gap', type=float, default=6.0)
    return ap.parse_args(argv)


def main(argv=None):
    args = parse(argv)
    print('REALE BEWEGUNG - Rueckweg nach Abbruch. Strg+C ist KEIN Not-Halt.')
    report = {'time_utc': datetime.now(timezone.utc).isoformat(), 'args': vars(args),
              'completed': False, 'segments': []}
    bus = None
    code = 0
    try:
        bus = gz.GsUsbBus()
        run(gz.Robot(bus), args, report)
    except (Exception, KeyboardInterrupt) as exc:
        report['error'] = str(exc) or 'Strg+C'
        print('GESTOPPT:', report['error'])
        code = 2
    finally:
        if bus is not None:
            bus.close()
        d = ROOT / 'reports-history'
        d.mkdir(exist_ok=True)
        p = d / (datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ') + '-ziel1-recover.json')
        p.write_text(json.dumps(report, indent=1), encoding='utf-8')
        (ROOT / 'ziel1_last_report.json').write_text(json.dumps(report, indent=1), encoding='utf-8')
        print('Protokoll:', p)
    return code


if __name__ == '__main__':
    raise SystemExit(main())
