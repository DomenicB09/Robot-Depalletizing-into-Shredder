"""PiPER Motortest: jedes Gelenk einzeln, dann kombinierte Sequenz, Greifer, zurueck auf Null.

Getestet wird in aufgerichteter Ausgangspose (J2 +30, J3 -60), damit das Handgelenk nicht
gegen das eigene Schultergelenk schlaegt (in Nullstellung ist der Arm zusammengeklappt).

Voraussetzung: Arm in CAN/MOVE_J mit aktiven Motoren (z. B. nach START_NULLFAHRT.cmd).
Protokolliert je Motor: max. Geschwindigkeit, max. Strom, Temperaturen, Nachlauffehler.
Abbruch bei Fehlerstatus, Moduswechsel, Nachlauffehler > --max-tracking Grad.
Strg+C ist KEIN Not-Halt.
"""
import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import struct
import time

import go_zero as gz

ROOT = Path(__file__).resolve().parent

# In der Nullstellung liegt der Unterarm zusammengeklappt ueber der Schulter. Dort schlaegt
# das Handgelenk (J5) beim Kippen gegen das eigene Schultergelenk. Deshalb werden J4-J6 und
# die Kombi-Bewegungen in einer aufgerichteten Ausgangspose getestet (J2 +30, J3 -60).
SAFE = [0, 30, -60, 0, 0, 0]


def at_safe(**kw):
    pose = list(SAFE)
    for k, v in kw.items():
        pose[int(k[1]) - 1] = v
    return pose


INDIVIDUAL = [
    ('Gelenk 1 links',   at_safe(j1=45)),
    ('Gelenk 1 rechts',  at_safe(j1=-45)),
    ('Gelenk 1 Mitte',   SAFE),
    ('Gelenk 2 heben',   at_safe(j2=50)),
    ('Gelenk 2 zurueck', SAFE),
    ('Gelenk 3 strecken', at_safe(j3=-85)),
    ('Gelenk 3 zurueck', SAFE),
    ('Gelenk 4 +',       at_safe(j4=60)),
    ('Gelenk 4 -',       at_safe(j4=-60)),
    ('Gelenk 4 Mitte',   SAFE),
    ('Gelenk 5 +',       at_safe(j5=40)),
    ('Gelenk 5 -',       at_safe(j5=-40)),
    ('Gelenk 5 Mitte',   SAFE),
    ('Gelenk 6 +',       at_safe(j6=90)),
    ('Gelenk 6 -',       at_safe(j6=-90)),
    ('Gelenk 6 Mitte',   SAFE),
]
COMBO = [
    ('Welle links',     [40, 40, -70, 0, 25, 90]),
    ('Welle rechts',    [-40, 40, -70, 0, -25, -90]),
    ('Gross links',     [40, 45, -75, 45, 25, 90]),
    ('Gross rechts',    [-40, 45, -75, -45, -25, -90]),
    ('Verbeugung',      SAFE),
]
HOME = [('Handgelenk gerade', SAFE), ('Zusammenfalten (Null)', [0, 0, 0, 0, 0, 0])]


class Stats:
    def __init__(self):
        self.max_speed = [0.0] * 6      # rad/s
        self.max_current = [0.0] * 6    # A
        self.max_track = [0.0] * 6      # Grad
        self.temps_before = None
        self.temps_after = None

    def update(self, latest, actual, target):
        for i in range(6):
            fb = latest.get(0x251 + i)
            if fb:
                spd, cur = struct.unpack('>hh', fb[0:4])
                self.max_speed[i] = max(self.max_speed[i], abs(spd) / 1000)
                self.max_current[i] = max(self.max_current[i], abs(cur) / 1000)
            self.max_track[i] = max(self.max_track[i], abs(actual[i] - target[i]) / 1000)


def temps(latest):
    out = []
    for k in range(0x261, 0x267):
        d = latest.get(k)
        if d is None:
            out.append(None)
            continue
        vol = struct.unpack('>H', d[0:2])[0] / 10
        foc = struct.unpack('>h', d[2:4])[0]
        mot = struct.unpack('>b', d[4:5])[0]
        out.append({'spannung_V': vol, 'treiber_C': foc, 'motor_C': mot})
    return out


def ensure_can(r, args, log):
    st = r.latest[0x2A1]
    if st[1] != 0 or st[6:8] != b'\0\0':
        raise gz.StopError(f'Arm meldet Fehler ({st.hex(" ")}).')
    if r.mode == 0x01 and st[2] == 0x01 and gz.motors_enabled(r.latest):
        return
    if r.mode == 0x02:
        raise gz.StopError('Arm im Teach-Modus. Erst START_NULLFAHRT.cmd ausfuehren.')
    log('Wechsel in CAN/MOVE_J ...')
    deadline = r.clock() + 3
    while not gz.motors_enabled(r.latest):
        if r.clock() > deadline:
            raise gz.StopError('Motoren lassen sich nicht freigeben.')
        r.enable_all()
        r.read_for(0.3)
    hold = gz.clamp_sdk(r.angles())
    r.send_target(hold)
    r.set_can_movej(args.speed)
    r.send_target(hold)
    r.read_for(1.5)
    if r.mode != 0x01 or r.latest[0x2A1][2] != 0x01:
        raise gz.StopError('Kein CAN/MOVE_J. Erst START_NULLFAHRT.cmd ausfuehren.')


def move(r, args, stats, report, name, goal_deg, log):
    goal = [round(g * 1000) for g in goal_deg]
    gz.joint_frames(goal)                       # prueft SDK-Grenzen
    start = gz.clamp_sdk(r.angles())
    dist = max(abs(g - s) for g, s in zip(goal, start)) / 1000
    duration = max(0.5, dist / args.vel)
    cycle = 0.1
    steps = max(1, math.ceil(duration / cycle))
    log(f'> {name:<18} {dist:5.1f} Grad in {duration:4.1f} s')
    worst = 0.0
    for k in range(1, steps + 1):
        s = 0.5 - 0.5 * math.cos(math.pi * k / steps)   # weiche Rampe
        target = [round(a + (b - a) * s) for a, b in zip(start, goal)]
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
    # Einschwingen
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
    report['segments'].append({'name': name, 'goal_deg': goal_deg, 'max_lag_deg': round(worst, 2),
                               'final_deg': [round(a / 1000, 2) for a in actual]})


def gripper(r, report, log):
    if 0x2A8 not in r.latest:
        log('Greifer: keine Rueckmeldung, uebersprungen.')
        report['gripper'] = 'keine Rueckmeldung'
        return
    res = {}
    for name, width_um in (('auf', 50000), ('zu', 0)):
        log(f'> Greifer {name}')
        for _ in range(20):
            r.send(0x159, struct.pack('>iHBB', width_um, 1000, 0x01, 0x00))
            r.read_for(0.1)
        width = struct.unpack('>i', r.latest[0x2A8][0:4])[0]
        res[name] = round(width / 1000, 1)
    log(f'  Greifer gemessen: auf {res["auf"]} mm, zu {res["zu"]} mm')
    report['gripper'] = res


def run(r, args, report, log=print):
    r.read_for(1.0)
    r.fresh()
    ensure_can(r, args, log)
    start = r.angles()
    gz.check_pose(start, {}, 30)
    stats = Stats()
    stats.temps_before = temps(r.latest)
    r.latch_faults = True
    t0 = r.clock()
    cur = [round(a / 1000, 3) for a in gz.clamp_sdk(start)]
    lift = [cur[0], SAFE[1], SAFE[2], cur[3], cur[4], cur[5]]
    seq = ([('Freifahren (J2/J3)', lift), ('Ausgangspose', SAFE)]
           + (INDIVIDUAL if not args.only_combo else [])
           + (COMBO if not args.only_single else []))
    for name, pose in seq:
        move(r, args, stats, report, name, pose, log)
    if not args.no_gripper:
        gripper(r, report, log)
    for name, pose in HOME:
        move(r, args, stats, report, name, pose, log)
    seq = seq + HOME
    stats.temps_after = temps(r.latest)
    report['duration_s'] = round(r.clock() - t0, 1)
    report['motors'] = [{
        'gelenk': i + 1,
        'max_geschwindigkeit_rad_s': round(stats.max_speed[i], 3),
        'max_strom_A': round(stats.max_current[i], 3),
        'max_nachlauf_grad': round(stats.max_track[i], 2),
        'temperatur_vorher': stats.temps_before[i],
        'temperatur_nachher': stats.temps_after[i],
    } for i in range(6)]
    report['completed'] = True
    log('')
    log('ERGEBNIS  Gelenk | max. Geschw. | max. Strom | max. Nachlauf | Motor-Temp vorher->nachher')
    for m in report['motors']:
        tb, ta = m['temperatur_vorher'], m['temperatur_nachher']
        tt = f"{tb['motor_C']} -> {ta['motor_C']} C" if tb and ta else '-'
        log(f"          {m['gelenk']:>6} | {m['max_geschwindigkeit_rad_s']:8.2f} rad/s | "
            f"{m['max_strom_A']:7.2f} A | {m['max_nachlauf_grad']:9.2f} Grad | {tt}")
    log(f'Alle {len(seq)} Bewegungen erfolgreich in {report["duration_s"]} s. Arm steht auf Null.')


def parse(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--execute', action='store_true')
    ap.add_argument('--vel', type=float, default=20.0, help='Gelenkgeschwindigkeit Grad/s (max 40)')
    ap.add_argument('--speed', type=int, default=40, help='MOVE_J-Geschwindigkeit in %% (max 60)')
    ap.add_argument('--max-tracking', type=float, default=8.0)
    ap.add_argument('--tolerance', type=float, default=1.0)
    ap.add_argument('--only-single', action='store_true')
    ap.add_argument('--only-combo', action='store_true')
    ap.add_argument('--no-gripper', action='store_true')
    a = ap.parse_args(argv)
    a.vel = max(1.0, min(40.0, a.vel))
    a.speed = max(1, min(60, a.speed))
    return a


def main(argv=None):
    args = parse(argv)
    seq = [('Freifahren (J2/J3)', 'aktuelle Pose, J2=30, J3=-60'), ('Ausgangspose', SAFE)] + INDIVIDUAL + COMBO + HOME
    if not args.execute:
        print('OFFLINE-VORSCHAU. Ablauf:')
        for name, pose in seq:
            print(f'  {name:<18} {pose}')
        print(f'Geschwindigkeit {args.vel} Grad/s, MOVE_J {args.speed} %. Start: START_MOTORTEST.cmd')
        return 0
    print('REALE ROBOTERBEWEGUNG - Motortest. Strg+C ist KEIN Not-Halt.')
    report = {'time_utc': datetime.now(timezone.utc).isoformat(), 'args': vars(args),
              'completed': False, 'segments': []}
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
        p = d / (datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ') + '-motortest.json')
        p.write_text(json.dumps(report, indent=1), encoding='utf-8')
        print('Protokoll:', p)
    return code


if __name__ == '__main__':
    raise SystemExit(main())
