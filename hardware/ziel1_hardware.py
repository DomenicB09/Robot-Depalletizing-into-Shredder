"""Ziel 1 am echten PiPER: die in der Simulation geprueften Gelenkbahnen nachfahren.

Quelle: ziel1_trajectories.json (= ziel1_report.json eines bestandenen Simulationslaufs:
MoveIt-Planung + unabhaengige MuJoCo-Nachpruefung, 0 Kollisionen). Es wird NICHT neu geplant,
der Arm faehrt exakt die gepruefte Gelenkbahn, nur langsamer.

Ablauf je Wuerfel (wie in der Simulation):
  anfahren -> Greifer auf (60 mm) -> absenken -> Greifer zu (40 mm) -> anheben -> zum Eimer -> Greifer auf
Davor: Freifahren (J2/J3) und Ausgangspose [0, 30, -60, 0, 0, 0].
Danach: zurueck zur Ausgangspose, dann Zusammenfalten auf Null (abschaltbar mit --stay).

Die Fahrten zwischen Ausgangspose, Eimer und den Wuerfeln setzt ziel1_graph.Roadmap aus den
geprueften Bahnen zusammen. Dadurch geht auch: ab Wuerfel K beginnen (--start), einen verfehlten
Wuerfel auslassen (--check-grasp) und nach dem laufenden Wuerfel sauber anhalten
(Datei fernstart/anhalten anlegen).

Sicherheit: Abbruch bei Fehlerstatus, Moduswechsel, Motorfehler, CAN-Fehlerframe oder
Nachlauffehler > --max-tracking Grad (Blockade/Kollision). Strg+C ist KEIN Not-Halt.

  python ziel1_hardware.py                       # Offline-Vorschau: Bahnen pruefen, kein Hardwarezugriff
  python ziel1_hardware.py --execute --cubes 1   # echter Arm, 1 Wuerfel
  python ziel1_hardware.py --execute --cubes 10  # alle 10 Wuerfel
  python ziel1_hardware.py --execute --cubes 10 --check-grasp --close-mm 36 --effort 0.5
"""
import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import struct

import go_zero as gz
import motor_test as mt
from ziel1_graph import Roadmap, load_report, path_length, to_millideg, J6_LIMIT  # noqa: F401

ROOT = Path(__file__).resolve().parent
TRAJ = ROOT / 'ziel1_trajectories.json'
STOP_FILE = ROOT / 'fernstart' / 'anhalten'   # existiert -> nach dem laufenden Wuerfel aufhoeren
HOME = mt.SAFE                         # = Ausgangspose der Simulation
GRIP_OPEN_UM = 60000                   # 2 x 0,030 m (ziel1_scene.yaml: gripper.open)
GRIP_CLOSE_UM = 40000                  # genau Wuerfelbreite 40 mm (Wunsch 02.11.2026; Simulation: 36 mm)
GRIP_EFFORT = 1000                     # 1 N


def cube_order(rm, args):
    order = [i for i in rm.cubes if i >= args.start][:args.cubes]
    if not order:
        raise gz.StopError(f'Keine Wuerfel ab Nummer {args.start} im Simulationslauf.')
    return order


def sequence(rm, args):
    """Ablauf als Generator. Liefert ('bahn', name, pts) | ('greifer', name, um) | ('halten', name, s)
    | ('wuerfel', i, status). Nach jedem 'greifer' bekommt er die gemessene Breite (mm oder None)."""
    here = rm.home

    def goto(node):
        nonlocal here
        route = rm.route(here, node)
        if route:                              # mehrere Transferbahnen ohne Halt dazwischen fahren
            pts = list(route[0][1])
            for _, more in route[1:]:
                pts += list(more[1:])
            yield ('bahn', ' + '.join(n for n, _ in route), pts)
        here = node

    if args.check is not None:                 # Pruefposition ueber einem Wuerfel
        c = rm.cube[args.check]
        tag = f'cube_{args.check:02d}:'
        yield from goto(c['ueber'])
        yield ('greifer', f'{tag} oeffnen', GRIP_OPEN_UM)
        yield ('bahn', *c['absenken'])
        yield ('halten', f'{tag} offen auf Greifhoehe (Ausrichtung pruefen)', args.hold)
        yield ('greifer', f'{tag} greifen', round(args.close_mm * 1000))
        yield ('halten', f'{tag} zu (Greifbreite pruefen)', args.hold)
        yield ('greifer', f'{tag} oeffnen', GRIP_OPEN_UM)
        yield ('bahn', c['absenken'][0] + ' (rueckwaerts)', c['absenken'][1][::-1])
        here = c['ueber']
        yield from goto(rm.home)
        return

    misses = 0
    for i in cube_order(rm, args):
        if STOP_FILE.exists():
            yield ('wuerfel', i, 'angehalten')
            break
        c = rm.cube[i]
        tag = f'cube_{i:02d}:'
        yield from goto(c['ueber'])
        yield ('greifer', f'{tag} oeffnen', GRIP_OPEN_UM)
        yield ('bahn', *c['absenken'])
        here = c['greif']
        width = yield ('greifer', f'{tag} greifen', round(args.close_mm * 1000))
        if args.check_grasp and width is not None and width < args.close_mm + args.grasp_margin:
            misses += 1
            yield ('greifer', f'{tag} oeffnen (nichts gegriffen)', GRIP_OPEN_UM)
            yield ('bahn', c['absenken'][0] + ' (rueckwaerts)', c['absenken'][1][::-1])
            here = c['ueber']
            yield ('wuerfel', i, 'verfehlt')
            if args.on_miss == 'stopp' or misses >= 2:
                break
            continue
        misses = 0
        (n1, p1), (n2, p2) = c['anheben'], c['zum_eimer']
        yield ('bahn', f'{n1} + zum Eimer', list(p1) + list(p2[1:]))   # anheben und weiter ohne Halt
        here = rm.eimer
        yield ('greifer', f'{tag} loslassen', GRIP_OPEN_UM)
        yield ('wuerfel', i, 'im Eimer' if args.check_grasp else 'abgelegt (ohne Greifkontrolle)')
    yield from goto(rm.home)


def hold(r, args, report, name, seconds, log):
    log(f'> HALTEN {name}: {seconds:.0f} s')
    pose = gz.clamp_sdk(r.angles())
    end = r.clock() + seconds
    while r.clock() < end:
        r.send_target(pose)
        r.read_for(0.1)
        if r.mode != 0x01:
            raise gz.StopError('Arm hat die CAN-Steuerung verlassen.')
    report['segments'].append({'name': name, 'max_lag_deg': 0.0, 'halten_s': seconds,
                               'pose_deg': [round(a / 1000, 2) for a in r.angles()]})


def sample(pts, s):
    """Punkt bei Bogenlaenge s (Grad, Max-Gelenk-Metrik) entlang der Polylinie."""
    acc = 0.0
    for p, q in zip(pts, pts[1:]):
        d = max(abs(b - a) for a, b in zip(p, q)) / 1000
        if d > 0 and acc + d >= s:
            t = (s - acc) / d
            return [round(a + (b - a) * t) for a, b in zip(p, q)]
        acc += d
    return list(pts[-1])


def play(r, args, stats, report, name, pts, log):
    start = r.angles()
    dev = max(abs(a - b) for a, b in zip(start, pts[0])) / 1000
    if dev > args.start_tol:
        raise gz.StopError(f'{name}: Arm steht {dev:.1f} Grad neben dem Bahnanfang (Grenze {args.start_tol}).')
    length = path_length(pts)
    duration = max(0.8, 1.6 * length / args.vel)          # Spitzengeschwindigkeit ca. args.vel
    cycle = 0.1
    steps = max(1, math.ceil(duration / cycle))
    log(f'> {name:<36} {length:6.1f} Grad Weg, {duration:4.1f} s')
    worst = 0.0
    for k in range(1, steps + 1):
        s = 0.5 - 0.5 * math.cos(math.pi * k / steps)
        target = sample(pts, s * length)
        r.send_target(target)
        if k % 10 == 1:
            r.set_can_movej(args.speed)
        r.read_for(cycle)
        if r.mode != 0x01:
            raise gz.StopError('Arm hat die CAN-Steuerung verlassen.')
        actual = r.angles()
        stats.update(r.latest, actual, target)
        err = max(abs(a - t) for a, t in zip(actual, target)) / 1000
        worst = max(worst, err)
        if err > args.max_tracking:
            raise gz.StopError(f'{name}: Nachlauffehler {err:.1f} Grad > {args.max_tracking} Grad '
                               '(Blockade/Kollision?).')
    goal = pts[-1]
    deadline = r.clock() + 4.0
    while True:
        r.send_target(goal)
        r.read_for(cycle)
        actual = r.angles()
        dev = max(abs(a - g) for a, g in zip(actual, goal)) / 1000
        if dev <= args.tolerance:
            break
        if r.clock() > deadline:
            raise gz.StopError(f'{name}: Ziel nicht erreicht (Abweichung {dev:.2f} Grad).')
    report['segments'].append({'name': name, 'n_points': len(pts), 'weg_grad': round(length, 1),
                               'max_lag_deg': round(worst, 2), 'end_error_deg': round(dev, 2),
                               'final_deg': [round(a / 1000, 2) for a in actual]})


def grip(r, args, report, name, width_um, log):
    if args.no_gripper:
        return None
    hold = r.angles()
    last, still, t0 = None, 0, r.clock()
    for k in range(round(args.grip_time / 0.1)):
        r.send(0x159, struct.pack('>iHBB', width_um, round(args.effort * 1000), 0x01, 0x00))
        r.send_target(gz.clamp_sdk(hold))
        r.read_for(0.1)
        fb = r.latest.get(0x2A8)
        if fb is None:
            continue
        w = struct.unpack('>i', fb[0:4])[0]
        still = still + 1 if last is not None and abs(w - last) < 300 else 0
        last = w
        # fertig, sobald der Greifer am Ziel ist oder an einem Wuerfel steht (0,3 s keine Bewegung)
        if r.clock() - t0 >= 0.4 and (abs(w - width_um) < 1000 or still >= 3):
            break
    fb = r.latest.get(0x2A8)
    meas = round(struct.unpack('>i', fb[0:4])[0] / 1000, 1) if fb else None
    log(f'> Greifer {name:<29} Soll {width_um / 1000:.0f} mm, gemessen {meas} mm')
    report['gripper'].append({'name': name, 'soll_mm': width_um / 1000, 'ist_mm': meas})
    return meas


def run(r, args, report, log=print):
    rep = load_report(args.trajectories)
    rm = Roadmap(rep)
    report['source'] = {'time_utc': rep.get('time_utc'), 'passed': rep.get('passed')}
    report['cubes'] = []
    try:
        STOP_FILE.unlink()                     # alte Anhalte-Anforderung verwerfen
    except OSError:
        pass
    r.read_for(1.0)
    r.fresh()
    mt.ensure_can(r, args, log)
    start = r.angles()
    gz.check_pose(start, {}, 30)
    stats = mt.Stats()
    stats.temps_before = mt.temps(r.latest)
    r.latch_faults = True
    t0 = r.clock()
    cur = [round(a / 1000, 3) for a in gz.clamp_sdk(start)]
    mt.move(r, args, stats, report, 'Freifahren (J2/J3)', [cur[0], HOME[1], HOME[2], cur[3], cur[4], cur[5]], log)
    mt.move(r, args, stats, report, 'Ausgangspose', HOME, log)
    if not args.no_gripper:
        grip(r, args, report, 'Start: zu (wie Simulation)', 0, log)
    t_cube = r.clock()
    gen = sequence(rm, args)
    action = next(gen)
    while True:
        kind, name, data = action
        result = None
        if kind == 'bahn':
            play(r, args, stats, report, name, data, log)
        elif kind == 'halten':
            hold(r, args, report, name, data, log)
        elif kind == 'greifer':
            result = grip(r, args, report, name, data, log)
        else:
            report['cubes'].append({'wuerfel': name, 'status': data, 'dauer_s': round(r.clock() - t_cube, 1)})
            log(f'=== Wuerfel {name}: {data} ({r.clock() - t_cube:.0f} s) ===')
            t_cube = r.clock()
        try:
            action = gen.send(result)
        except StopIteration:
            break
    if not args.stay:
        mt.move(r, args, stats, report, 'Zusammenfalten (Null)', [0, 0, 0, 0, 0, 0], log)
    stats.temps_after = mt.temps(r.latest)
    report['duration_s'] = round(r.clock() - t0, 1)
    report['motors'] = [{'gelenk': i + 1, 'max_strom_A': round(stats.max_current[i], 3),
                         'max_nachlauf_grad': round(stats.max_track[i], 2)} for i in range(6)]
    report['completed'] = True
    lag = max(s.get('max_lag_deg', 0) for s in report['segments'])
    log('')
    if args.check is not None:
        what = f'Pruefposition Wuerfel {args.check}'
    else:
        ok = sum(c['status'] != 'verfehlt' and c['status'] != 'angehalten' for c in report['cubes'])
        miss = [c['wuerfel'] for c in report['cubes'] if c['status'] == 'verfehlt']
        what = f'{ok} von {len(cube_order(rm, args))} Wuerfeln abgelegt' + (f', verfehlt: {miss}' if miss else '')
        if any(c['status'] == 'angehalten' for c in report['cubes']):
            what += ', auf Anforderung angehalten'
    log(f'FERTIG: {what}. {len(report["segments"])} Bewegungen in {report["duration_s"]} s, '
        f'groesster Nachlauf {lag:.1f} Grad.')


def parse(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--execute', action='store_true', help='Echter Arm (sonst Offline-Vorschau)')
    ap.add_argument('--cubes', type=int, default=1, help='Anzahl Wuerfel (Standard 1, alle: 10)')
    ap.add_argument('--start', type=int, default=0, help='Mit diesem Wuerfel beginnen (0-9), z. B. nach einem Abbruch')
    ap.add_argument('--check-grasp', action='store_true',
                    help='Greifkontrolle: Greifer bleibt am Wuerfel stehen -> gegriffen; schliesst bis Soll -> leer. '
                         'Braucht eine Greifbreite kleiner als der Wuerfel (z. B. --close-mm 36)')
    ap.add_argument('--grasp-margin', type=float, default=1.5, help='mm ueber Soll, ab denen ein Wuerfel als gegriffen gilt')
    ap.add_argument('--cube-mm', type=float, default=40.0, help='Kantenlaenge der echten Wuerfel in mm')
    ap.add_argument('--on-miss', choices=['weiter', 'stopp'], default='stopp',
                    help='Nichts gegriffen: aufhoeren (Standard) oder naechster Wuerfel. Achtung weiter: die Bahnen sind ohne den liegengebliebenen Wuerfel geprueft. 2 Fehlgriffe in Folge stoppen immer')
    ap.add_argument('--trajectories', default=str(TRAJ))
    ap.add_argument('--vel', type=float, default=10.0, help='Gelenkgeschwindigkeit Grad/s (max 30)')
    ap.add_argument('--speed', type=int, default=30, help='MOVE_J-Geschwindigkeit in %% (max 60)')
    ap.add_argument('--max-tracking', type=float, default=8.0)
    ap.add_argument('--tolerance', type=float, default=1.0)
    ap.add_argument('--start-tol', type=float, default=4.0, help='Max. Abstand zum Bahnanfang in Grad')
    ap.add_argument('--grip-time', type=float, default=1.5, help='Sekunden je Greiferbefehl')
    ap.add_argument('--no-gripper', action='store_true')
    ap.add_argument('--close-mm', type=float, default=GRIP_CLOSE_UM / 1000,
                    help='Greifbreite beim Zugreifen in mm (Standard 40 = Wuerfelbreite)')
    ap.add_argument('--effort', type=float, default=GRIP_EFFORT / 1000, help='Greifkraft in N (0,2-3)')
    ap.add_argument('--check', type=int, default=None, metavar='I',
                    help='Pruefposition: nur ueber Wuerfel I absenken, halten, zugreifen, zurueck')
    ap.add_argument('--hold', type=float, default=20.0, help='Haltezeit je Pruefschritt in s')
    ap.add_argument('--stay', action='store_true', help='Am Ende in Ausgangspose bleiben statt auf Null')
    a = ap.parse_args(argv)
    a.vel = max(1.0, min(30.0, a.vel))
    a.speed = max(1, min(60, a.speed))
    a.cubes = max(1, min(10, a.cubes))
    a.start = max(0, min(9, a.start))
    if a.check_grasp and a.close_mm > a.cube_mm - 2 * a.grasp_margin:
        ap.error(f'Greifkontrolle braucht --close-mm deutlich unter der Wuerfelbreite ({a.cube_mm} mm), '
                 f'z. B. --close-mm {a.cube_mm - 4:.0f}')
    a.close_mm = max(0.0, min(70.0, a.close_mm))
    a.effort = max(0.2, min(3.0, a.effort))
    if a.check is not None:
        a.check = max(0, min(9, a.check))
    return a


def preview(args):
    rep = load_report(args.trajectories)
    rm = Roadmap(rep)
    what = f'Pruefposition Wuerfel {args.check}' if args.check is not None else \
        f'Wuerfel {cube_order(rm, args)}'
    print(f'OFFLINE-VORSCHAU ({what}, {args.vel} Grad/s), Quelle: Simulationslauf {rep.get("time_utc")}')
    total = 0.0
    gen = sequence(rm, args)
    action = next(gen)
    while True:
        kind, name, data = action
        if kind == 'bahn':
            d = max(0.8, 1.6 * path_length(data) / args.vel)
            total += d
            print(f'  Bahn    {name:<44} {len(data):3d} Punkte, {path_length(data):6.1f} Grad, {d:4.1f} s')
        elif kind == 'halten':
            total += data
            print(f'  Halten  {name:<44} {data:.0f} s')
        elif kind == 'greifer':
            total += args.grip_time
            print(f'  Greifer {name:<44} {data / 1000:.0f} mm')
        else:
            print(f'  --- Wuerfel {name}: {data}')
        try:
            action = gen.send(None)
        except StopIteration:
            break
    print(f'Alle Punkte innerhalb der SDK-Grenzen und |J6| <= {J6_LIMIT // 1000} Grad. '
          f'Geschaetzte Dauer ohne Freifahren: {total / 60:.1f} min')


def main(argv=None):
    args = parse(argv)
    if not args.execute:
        preview(args)
        return 0
    what = f'Pruefposition Wuerfel {args.check}' if args.check is not None else f'{args.cubes} Wuerfel ab Nr. {args.start}'
    print(f'REALE ROBOTERBEWEGUNG - Ziel 1, {what}. Strg+C ist KEIN Not-Halt.')
    report = {'time_utc': datetime.now(timezone.utc).isoformat(), 'args': vars(args),
              'completed': False, 'segments': [], 'gripper': []}
    bus = robot = None
    code = 0
    try:
        bus = gz.GsUsbBus()
        robot = gz.Robot(bus)
        run(robot, args, report)
    except (Exception, KeyboardInterrupt) as exc:
        report['error'] = str(exc) or 'Strg+C'
        print('GESTOPPT:', report['error'])
        print('Keine weiteren Ziele. Arm haelt die letzte Zielposition.')
        code = 2
    finally:
        if bus is not None:
            report['bus'] = dict(bus.stats)
            bus.close()
        d = ROOT / 'reports-history'
        d.mkdir(exist_ok=True)
        p = d / (datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ') + '-ziel1.json')
        p.write_text(json.dumps(report, indent=1), encoding='utf-8')
        (ROOT / 'ziel1_last_report.json').write_text(json.dumps(report, indent=1), encoding='utf-8')
        print('Protokoll:', p)
    return code


if __name__ == '__main__':
    raise SystemExit(main())
