"""Ziel 1 am echten PiPER: die in der Simulation geprueften Gelenkbahnen nachfahren.

Quelle: ziel1_trajectories.json (= ziel1_report.json eines bestandenen Simulationslaufs:
MoveIt-Planung + unabhaengige MuJoCo-Nachpruefung, 0 Kollisionen). Es wird NICHT neu geplant,
der Arm faehrt exakt die gepruefte Gelenkbahn, nur langsamer.

Ablauf je Wuerfel (wie in der Simulation):
  anfahren -> Greifer auf (60 mm) -> absenken -> Greifer zu (36 mm) -> anheben -> zum Eimer -> Greifer auf
Davor: Freifahren (J2/J3) und Ausgangspose [0, 30, -60, 0, 0, 0].
Danach: zurueck zur Ausgangspose, dann Zusammenfalten auf Null (abschaltbar mit --stay).

Sicherheit: Abbruch bei Fehlerstatus, Moduswechsel, Motorfehler, CAN-Fehlerframe oder
Nachlauffehler > --max-tracking Grad (Blockade/Kollision). Strg+C ist KEIN Not-Halt.

  python ziel1_hardware.py                       # Offline-Vorschau: Bahnen pruefen, kein Hardwarezugriff
  python ziel1_hardware.py --execute --cubes 1   # echter Arm, 1 Wuerfel
"""
import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import struct

import go_zero as gz
import motor_test as mt

ROOT = Path(__file__).resolve().parent
TRAJ = ROOT / 'ziel1_trajectories.json'
HOME = mt.SAFE                         # = Ausgangspose der Simulation
GRIP_OPEN_UM = 60000                   # 2 x 0,030 m (ziel1_scene.yaml: gripper.open)
GRIP_CLOSE_UM = 36000                  # 2 x 0,018 m (Wuerfel 40 mm - 2 x 2 mm Rand)
GRIP_EFFORT = 1000                     # 1 N
J6_LIMIT = 90000                       # J6 blockiert real bei ca. -97 Grad (02.11.2026)


def load_plan(path, n_cubes):
    rep = json.loads(Path(path).read_text(encoding='utf-8'))
    if not rep.get('passed') or rep.get('collisions_found'):
        raise gz.StopError('Simulationslauf ist nicht bestanden, Bahnen werden nicht gefahren.')
    segs = rep['segments']
    plan = []
    for i in range(n_cubes):
        tag = f'cube_{i:02d}:'
        mine = [s for s in segs if s['segment'].startswith(tag)]
        if not mine:
            raise gz.StopError(f'Keine Bahnen fuer Wuerfel {i} in {path}')
        for s in mine:
            plan.append(('bahn', s['segment'], s['points_rad']))
            kind = s['segment'].split(':', 1)[1].strip()
            if kind.startswith('anfahren') and s is [m for m in mine if 'anfahren' in m['segment']][-1]:
                plan.append(('greifer', f'{tag} oeffnen', GRIP_OPEN_UM))
            elif kind == 'absenken':
                plan.append(('greifer', f'{tag} greifen', GRIP_CLOSE_UM))
            elif kind == 'zum Eimer':
                plan.append(('greifer', f'{tag} loslassen', GRIP_OPEN_UM))
    back = next(s for s in segs if s['segment'].startswith('zurueck'))
    plan.append(('bahn', back['segment'], back['points_rad']))
    return rep, plan


def to_millideg(points_rad):
    out = []
    for p in points_rad:
        q = [round(math.degrees(v) * 1000) for v in p]
        q = gz.clamp_sdk(q) if all(abs(a - b) <= 500 for a, b in zip(q, gz.clamp_sdk(q))) else q
        gz.joint_frames(q)             # wirft bei Verletzung der SDK-Grenzen
        if abs(q[5]) > J6_LIMIT:
            raise gz.StopError(f'Gelenk 6 = {q[5] / 1000:.1f} Grad, real nur +-{J6_LIMIT / 1000:.0f} Grad freigegeben. '
                               'Bahnen mit aktueller Simulation neu erzeugen.')
        out.append(q)
    return out


def path_length(pts):
    return sum(max(abs(b - a) for a, b in zip(p, q)) for p, q in zip(pts, pts[1:])) / 1000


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
        return
    hold = r.angles()
    for _ in range(round(args.grip_time / 0.1)):
        r.send(0x159, struct.pack('>iHBB', width_um, GRIP_EFFORT, 0x01, 0x00))
        r.send_target(gz.clamp_sdk(hold))
        r.read_for(0.1)
    fb = r.latest.get(0x2A8)
    meas = round(struct.unpack('>i', fb[0:4])[0] / 1000, 1) if fb else None
    log(f'> Greifer {name:<29} Soll {width_um / 1000:.0f} mm, gemessen {meas} mm')
    report['gripper'].append({'name': name, 'soll_mm': width_um / 1000, 'ist_mm': meas})


def run(r, args, report, log=print):
    rep, plan = load_plan(args.trajectories, args.cubes)
    report['source'] = {'time_utc': rep.get('time_utc'), 'passed': rep.get('passed')}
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
    for kind, name, data in plan:
        if kind == 'bahn':
            play(r, args, stats, report, name, to_millideg(data), log)
        else:
            grip(r, args, report, name, data, log)
    if not args.stay:
        mt.move(r, args, stats, report, 'Zusammenfalten (Null)', [0, 0, 0, 0, 0, 0], log)
    stats.temps_after = mt.temps(r.latest)
    report['duration_s'] = round(r.clock() - t0, 1)
    report['motors'] = [{'gelenk': i + 1, 'max_strom_A': round(stats.max_current[i], 3),
                         'max_nachlauf_grad': round(stats.max_track[i], 2)} for i in range(6)]
    report['completed'] = True
    lag = max(s['max_lag_deg'] for s in report['segments'])
    log('')
    log(f'FERTIG: {args.cubes} Wuerfel-Ablauf(e), {len(report["segments"])} Bewegungen in '
        f'{report["duration_s"]} s, groesster Nachlauf {lag:.1f} Grad.')


def parse(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--execute', action='store_true', help='Echter Arm (sonst Offline-Vorschau)')
    ap.add_argument('--cubes', type=int, default=1, help='Anzahl Wuerfel in Reihenfolge 0..9 (Standard 1)')
    ap.add_argument('--trajectories', default=str(TRAJ))
    ap.add_argument('--vel', type=float, default=10.0, help='Gelenkgeschwindigkeit Grad/s (max 30)')
    ap.add_argument('--speed', type=int, default=30, help='MOVE_J-Geschwindigkeit in %% (max 60)')
    ap.add_argument('--max-tracking', type=float, default=8.0)
    ap.add_argument('--tolerance', type=float, default=1.0)
    ap.add_argument('--start-tol', type=float, default=4.0, help='Max. Abstand zum Bahnanfang in Grad')
    ap.add_argument('--grip-time', type=float, default=1.5, help='Sekunden je Greiferbefehl')
    ap.add_argument('--no-gripper', action='store_true')
    ap.add_argument('--stay', action='store_true', help='Am Ende in Ausgangspose bleiben statt auf Null')
    a = ap.parse_args(argv)
    a.vel = max(1.0, min(30.0, a.vel))
    a.speed = max(1, min(60, a.speed))
    a.cubes = max(1, min(10, a.cubes))
    return a


def preview(args):
    rep, plan = load_plan(args.trajectories, args.cubes)
    print(f'OFFLINE-VORSCHAU ({args.cubes} Wuerfel, {args.vel} Grad/s), Quelle: Simulationslauf {rep.get("time_utc")}')
    total = 0.0
    for kind, name, data in plan:
        if kind == 'bahn':
            pts = to_millideg(data)
            d = max(0.8, 1.6 * path_length(pts) / args.vel)
            total += d
            print(f'  Bahn    {name:<36} {len(pts):3d} Punkte, {path_length(pts):6.1f} Grad, {d:4.1f} s, '
                  f'Ende {[round(v / 1000, 1) for v in pts[-1]]}')
        else:
            total += args.grip_time
            print(f'  Greifer {name:<36} {data / 1000:.0f} mm')
    print(f'Alle Punkte innerhalb der SDK-Grenzen. Geschaetzte Dauer ohne Freifahren: {total:.0f} s')


def main(argv=None):
    args = parse(argv)
    if not args.execute:
        preview(args)
        return 0
    print(f'REALE ROBOTERBEWEGUNG - Ziel 1, {args.cubes} Wuerfel. Strg+C ist KEIN Not-Halt.')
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
