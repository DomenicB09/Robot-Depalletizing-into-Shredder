"""Stufe 2 am echten PiPER: Kamera findet die Wuerfel, Arm greift sie und laesst sie links (J1 +90 Grad) fallen.

Ablauf je Wuerfel: Ausgangspose -> Kamerabild (Arm aus dem Bild) -> Wuerfel waehlen (naechster, der
senkrecht greifbar ist) -> Zwischenpose -> Anfahrpunkt 5 cm ueber dem Greifpunkt -> senkrecht absenken
(Fingerspitzen 1 cm ueber dem Brett) -> zugreifen -> anheben -> Zwischenpose -> links fallen lassen -> zurueck.
Jede Bahn wird vorher gegen die gemessene Brettebene geprueft.

  python stufe2.py                       # nur Kamera: Wuerfel erkennen und planen, Bild speichern, KEINE Bewegung
  python stufe2.py --execute --cubes 1   # echter Arm, ein Wuerfel
  python stufe2.py --execute --farbe rot

Strg+C ist KEIN Not-Halt. Anhalten nach dem laufenden Wuerfel: Datei fernstart/anhalten anlegen.
"""
import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import sys

import numpy as np

import stufe2_core as sc

ROOT = Path(__file__).resolve().parent
CAL = ROOT / 'kalibrierung' / 'kamera_kalibrierung.json'
OUT = ROOT / 'stufe2'
STOP_FILE = ROOT / 'fernstart' / 'anhalten'


class Camera:
    def __init__(self):
        import pyrealsense2 as rs
        self.rs = rs
        self.pipe = rs.pipeline()
        cfg = rs.config()
        cfg.enable_stream(rs.stream.color, 1280, 720, rs.format.rgb8, 15)
        cfg.enable_stream(rs.stream.depth, 1280, 720, rs.format.z16, 15)
        prof = self.pipe.start(cfg)
        self.scale = prof.get_device().first_depth_sensor().get_depth_scale()
        self.align = rs.align(rs.stream.color)
        for _ in range(30):
            self.pipe.wait_for_frames(5000)

    def snapshot(self, n=5):
        """Mittel der gueltigen Tiefenwerte aus n Bildern (schneller als Median, Ausreisser selten)."""
        acc = cnt = color = None
        got = 0
        while got < n:
            fs = self.align.process(self.pipe.wait_for_frames(5000))
            d, c = fs.get_depth_frame(), fs.get_color_frame()
            if not d or not c:
                continue
            z = np.asanyarray(d.get_data())
            if acc is None:
                acc = np.zeros(z.shape, np.float32)
                cnt = np.zeros(z.shape, np.uint8)
            acc += z
            cnt += z > 0
            color = np.asanyarray(c.get_data()).copy()
            got += 1
        depth = np.where(cnt > 0, acc / np.maximum(cnt, 1), 0.0) * self.scale
        return color, depth

    def close(self):
        self.pipe.stop()


def overlay(path, color, cubes, cal, target=None, plan=None):
    import cv2
    img = cv2.cvtColor(color, cv2.COLOR_RGB2BGR)
    K = cal['intr']
    Tcb = np.linalg.inv(cal['T_bc'])

    def proj(P):
        Pc = (Tcb[:3, :3] @ np.asarray(P, float).T).T + Tcb[:3, 3]
        return np.round(np.c_[K['fx'] * Pc[:, 0] / Pc[:, 2] + K['ppx'], K['fy'] * Pc[:, 1] / Pc[:, 2] + K['ppy']]).astype(int)

    for i, c in enumerate(cubes):
        u, v = proj([[c['x'], c['y'], c['oben_z']]])[0]
        col = (0, 200, 0) if c is target else ((80, 80, 255) if c.get('grund') else (255, 255, 255))
        if 'laenge' in c:                    # Objekt: gemessene Grundflaeche als Rechteck
            a = math.radians(c['drehung_grad'])
            ua, va = np.array([math.cos(a), math.sin(a), 0]), np.array([-math.sin(a), math.cos(a), 0])
            p = np.array([c['x'], c['y'], c['oben_z']])
            hl, hw = c['laenge'] / 2, c['breite'] / 2
            cv2.polylines(img, [proj([p + ua * hl + va * hw, p - ua * hl + va * hw, p - ua * hl - va * hw, p + ua * hl - va * hw])],
                          True, col, 2, cv2.LINE_AA)
        else:
            cv2.circle(img, (u, v), 22, col, 2, cv2.LINE_AA)
        txt = f"{i + 1} {c['farbe']} x{c['x'] * 100:.1f} y{c['y'] * 100:+.1f}" + ('' if 'laenge' in c else f" h{c['hoehe'] * 1000:.0f}mm")
        if c.get('grund'):
            txt += f" ({c['grund']})"
        cv2.putText(img, txt, (u + 26, v + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.putText(img, txt, (u + 26, v + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1, cv2.LINE_AA)
    if target is not None and plan and 'yaw_grad' in plan:
        a = math.radians(plan['yaw_grad'])
        d = np.array([math.cos(a), math.sin(a), 0]) * (plan.get('oeffnen_mm', 60) / 2000)
        p0 = np.array([target['x'], target['y'], target['oben_z']])
        e = proj([p0 - d, p0 + d])
        cv2.line(img, tuple(e[0]), tuple(e[1]), (0, 200, 0), 3, cv2.LINE_AA)   # Schliessrichtung der Backen
    cv2.imwrite(str(path), img, [cv2.IMWRITE_JPEG_QUALITY, 90])


def near(a, b, d=0.015):
    return math.hypot(a['x'] - b['x'], a['y'] - b['y']) < d


def look(cam, cal, args, log, tag, skip=(), on_detect=None, plan_all=False):
    import time
    t0 = time.perf_counter()
    color, depth = cam.snapshot(args.frames)
    t1 = time.perf_counter()
    import objekte as ob
    intrusion = []
    if args.objekte:
        cubes, plane = ob.detect_objects(cal, color, depth)
        intrusion = [o for o in cubes if o['hoehe'] > sc.INTRUSION_HEIGHT]
        for o in cubes:                     # Beschriftung wie bei den Wuerfeln
            o['farbe'] = f"{o['form']} {o['laenge'] * 1000:.0f}x{o['breite'] * 1000:.0f}x{o['hoehe'] * 1000:.0f}"
            o['oben_z'] = o['brett_z'] + o['hoehe']
    else:
        cubes, plane = sc.detect(cal, color, depth)
        intrusion = [o for o in ob.detect_objects(cal, color, depth)[0] if o['hoehe'] > sc.INTRUSION_HEIGHT]
    t2 = time.perf_counter()
    if intrusion:                           # Hand/Arm/Gegenstand im Arbeitsbereich: nichts planen
        o = max(intrusion, key=lambda q: q['hoehe'])
        log(f"STOERUNG: etwas {o['hoehe'] * 100:.0f} cm Hohes bei x {o['x'] * 100:.0f} / y {o['y'] * 100:+.0f} cm im Arbeitsbereich "
            f"(Person?). Es wird nicht gegriffen.")
        OUT.mkdir(exist_ok=True)
        overlay(OUT / f'{tag}_stoerung.jpg', color, cubes, cal)
        return None, plane, None, None
    if on_detect is not None:
        on_detect(cubes)                   # z. B. vorigen Griff bestaetigen, bevor neu geplant wird
    plans = []
    target = tplan = None
    for c in cubes:
        if args.farbe and c['farbe'] != args.farbe:
            plans.append({'fehler': 'andere Farbe'})
            continue
        if any(near(c, s) for s in skip):
            plans.append({'fehler': 'nach 2 Fehlversuchen ausgelassen'})
            continue
        if target is not None and not plan_all:      # Planen kostet ~1-5 s je Wuerfel: nur bis zum ersten greifbaren
            plans.append({'fehler': None})
            continue
        others = [o for o in cubes if o is not c]
        p = sc.plan_grasp(c, cal, plane, others) if args.objekte else sc.plan_pick(c, cal, plane, others)
        plans.append(p)
        if target is None and 'fehler' not in p:
            target, tplan = c, p
    t3 = time.perf_counter()
    log(f"Kamera: {len(cubes)} {'Objekte' if args.objekte else 'Wuerfel'} (Aufnahme {t1 - t0:.1f} s, Erkennung {t2 - t1:.1f} s, Planung {t3 - t2:.1f} s), "
        f"Brett {plane[2] * 1000:+.1f} mm + Neigung "
        f"{math.degrees(math.atan(plane[0])):.2f}/{math.degrees(math.atan(plane[1])):.2f} Grad")
    for i, (c, p) in enumerate(zip(cubes, plans)):
        c['grund'] = p.get('fehler')
        state = p.get('fehler') or ('greifbar' if 'fehler' not in p else 'noch nicht geplant')
        log(f"  {i + 1} {c['farbe']:<6} x {c['x'] * 100:5.1f} cm  y {c['y'] * 100:+5.1f} cm  Hoehe {c['hoehe'] * 1000:4.1f} mm  "
            f"Drehung {c['drehung_grad']:+5.1f} Grad  -> {state}")
    OUT.mkdir(exist_ok=True)
    overlay(OUT / f'{tag}.jpg', color, cubes, cal, target, tplan)
    return cubes, plane, target, tplan


def to_mdeg(path):
    return [[round(v * 1000) for v in q] for q in path]


def resync(r):
    """Nach einer Pause ohne CAN-Lesen: alte Frames verwerfen, frische Rueckmeldungen abwarten."""
    q = getattr(r.bus, 'queue', None)
    if q is not None:
        q.clear()
    r.read_for(0.5)
    r.fresh()


def run(r, cam, cal, args, report, log=print):
    import go_zero as gz
    import motor_test as mt
    import ziel1_hardware as zh
    try:
        STOP_FILE.unlink()
    except OSError:
        pass
    r.read_for(1.0)
    r.fresh()
    mt.ensure_can(r, args, log)
    gz.check_pose(r.angles(), {}, 130)
    stats = mt.Stats()
    r.latch_faults = True
    cur = [round(a / 1000, 3) for a in gz.clamp_sdk(r.angles())]
    if max(abs(c - d) for c, d in zip(cur, sc.DROP)) < 2.0:      # nach Abbruch in der Ablagepose
        mt.move(r, args, stats, report, 'Zwischenpose', sc.HUB, log)
        mt.move(r, args, stats, report, 'Ausgangspose', sc.HOME, log)
        cur = list(sc.HOME)
    if max(abs(c - h) for c, h in zip(cur, sc.HOME)) > 1.0:
        mt.move(r, args, stats, report, 'Freifahren (J2/J3)', [cur[0], sc.HOME[1], sc.HOME[2], cur[3], cur[4], cur[5]], log)
        mt.move(r, args, stats, report, 'Ausgangspose', sc.HOME, log)
    report['wuerfel'] = []
    fails, skip, pending, misses = [], [], None, 0
    t_run = r.clock()

    def confirm(cubes):
        """Vorigen Griff mit dem neuen Kamerabild pruefen: liegt der Wuerfel noch da?"""
        nonlocal pending
        if pending is not None:
            still = any(near(c, pending) for c in cubes)
            pending['kamera'] = 'liegt noch' if still else 'weg'
            if pending['status'] == 'abgelegt' and still:
                pending['status'] = 'verloren (Greifer zu, Wuerfel liegt noch)'
                fails.append(pending)
                if sum(near(f, pending) for f in fails) >= 2:
                    skip.append(pending)
            pending = None

    cubes = []
    for n in range(args.cubes + 4):
        if len([w for w in report['wuerfel'] if w['status'] == 'abgelegt']) >= args.cubes:
            break
        if STOP_FILE.exists():
            log('Anhalten angefordert.')
            break
        tag = datetime.now().strftime('%Y%m%d_%H%M%S')
        t0 = r.clock()
        cubes, plane, target, plan = look(cam, cal, args, log, tag, skip, confirm)
        waited = 0
        while cubes is None:           # Stoerung: Arm haelt still, alle 2 s neu schauen, max. 60 s
            resync(r)
            if waited >= 60 or STOP_FILE.exists():
                raise gz.StopError('Arbeitsbereich nicht frei (Person/Gegenstand im Kamerabild).')
            r.read_for(2.0)
            waited += 2
            cubes, plane, target, plan = look(cam, cal, args, log, tag + f'_w{waited}', skip, confirm)
        t_plan = r.clock() - t0
        resync(r)                      # waehrend Kamera/Planung wurde nicht gelesen
        if target is None:
            log('Kein greifbares Teil (mehr).')
            if cubes:                      # Gruende fuer die restlichen Wuerfel festhalten
                look(cam, cal, args, log, tag + '_rest', skip, plan_all=True)
                resync(r)
            break
        log(f"=== {'Objekt' if args.objekte else 'Wuerfel'} {target['farbe']} bei x {target['x'] * 100:.1f} / y {target['y'] * 100:+.1f} cm, "
            f"Backen {plan['yaw_grad']:+.0f} Grad, gekippt {plan['kipp_grad']} Grad, "
            f"Fingerspitzen {plan['abstand_absenken_mm']:.0f} mm ueber dem Brett ===")
        open_mm = plan.get('oeffnen_mm', sc.OPEN_MM)
        zh.grip(r, args, report, 'auf', round(open_mm * 1000), log)
        mt.move(r, args, stats, report, 'Zwischenpose', sc.HUB, log)     # von Ausgangs- oder Ablagepose
        zh.play(r, args, stats, report, 'Anfahren', to_mdeg(plan['anfahren']), log)
        zh.play(r, args, stats, report, 'Absenken', to_mdeg(plan['absenken']), log)
        close_mm = 5.0 if args.objekte else sc.CLOSE_MM                  # Holz gibt nicht nach: Greifer stoppt am Teil
        meas = zh.grip(r, args, report, 'zu', round(close_mm * 1000), log)
        zh.play(r, args, stats, report, 'Anheben', to_mdeg(plan['anheben']), log)
        zh.play(r, args, stats, report, 'Zurueck', to_mdeg(plan['zurueck']), log)
        min_mm = max(6.0, 0.5 * target['breite'] * 1000) if args.objekte else sc.MIN_GRIP_MM
        got = args.no_gripper or (meas is not None and meas >= min_mm)
        if got:
            mt.move(r, args, stats, report, 'Ablage links', sc.DROP, log)
            zh.grip(r, args, report, 'loslassen', round(open_mm * 1000), log)
            # naechstes Kamerabild direkt aus der Ablagepose (Arm steht links, ausserhalb des Bildes)
        else:
            mt.move(r, args, stats, report, 'Ablage links (leer)', sc.DROP, log)
        status = 'abgelegt' if got else 'verfehlt'
        pending = {'farbe': target['farbe'], 'x': target['x'], 'y': target['y'], 'hoehe': target['hoehe'],
                   'drehung_grad': target['drehung_grad'], 'kipp_grad': plan['kipp_grad'], 'greifer_mm': meas,
                   'status': status, 'dauer_s': round(r.clock() - t0, 1), 'kamera_planung_s': round(t_plan, 1),
                   'bild': f'{tag}.jpg'}
        report['wuerfel'].append(pending)
        log(f'=== {status} (Greifer {meas} mm, {pending["dauer_s"]:.0f} s) ===')
        if got:
            misses = 0
        else:
            misses += 1
            fails.append(target)
            if sum(near(f, target) for f in fails) >= 2:
                skip.append(target)
            if misses >= 3:
                log('Drei Fehlgriffe in Folge: Abbruch, Bilder in stufe2/ pruefen.')
                break
    if pending is not None:                       # letzten Griff noch mit der Kamera pruefen
        cubes = look(cam, cal, args, log, datetime.now().strftime('%Y%m%d_%H%M%S') + '_ende', skip, confirm, plan_all=True)[0] or []
        resync(r)
    cubes = cubes or []
    report['uebrig'] = [{'farbe': c['farbe'], 'x': c['x'], 'y': c['y'], 'grund': c.get('grund')} for c in cubes]
    report['dauer_lauf_s'] = round(r.clock() - t_run, 1)
    resync(r)                          # sicher frische Rueckmeldungen vor den letzten Fahrten
    cur = [a / 1000 for a in r.angles()]
    if max(abs(c - h) for c, h in zip(cur, sc.HOME)) > 1.0:
        if abs(cur[0] - sc.DROP[0]) < 1.0:
            mt.move(r, args, stats, report, 'Zwischenpose', sc.HUB, log)
        mt.move(r, args, stats, report, 'Ausgangspose', sc.HOME, log)
    if not args.stay:
        mt.move(r, args, stats, report, 'Zusammenfalten (Null)', [0, 0, 0, 0, 0, 0], log)
    report['completed'] = True


def write_testreihe(report, args, log=print):
    """Ergebnis eines Laufs als Tabelle: stufe2/testreihe/lauf_N.md + Zeilen in testreihe.csv."""
    d = OUT / ('testreihe_m4' if args.objekte else 'testreihe')
    d.mkdir(parents=True, exist_ok=True)
    n = len(list(d.glob('lauf_*.md'))) + 1
    rows = report.get('wuerfel', [])
    ok = sum(w['status'] == 'abgelegt' and w.get('kamera') == 'weg' for w in rows)
    tries = len(rows)
    rest = report.get('uebrig', [])
    lines = [f"# {'Meilenstein 4' if args.objekte else 'Stufe 2'} Testlauf {n} ({report['time_utc'][:16].replace('T', ' ')} UTC)", '',
             f"Geschwindigkeit {args.vel} Grad/s, MOVE_J {args.speed} %, Greiferzeit {args.grip_time} s. "
             f"Laufzeit {report.get('dauer_lauf_s', 0):.0f} s." + (f" ABBRUCH: {report['error']}" if report.get('error') else ''), '',
             f"**Erfolgreich abgelegt: {ok} von {tries} Greifversuchen**, nicht versucht: {len(rest)}", '',
             '| Nr | Objekt | x [cm] | y [cm] | Drehung [Grad] | gekippt [Grad] | Greifer [mm] | Ergebnis | Kamera danach | Dauer [s] | davon Kamera+Planung [s] |',
             '|---|---|---|---|---|---|---|---|---|---|---|']
    for i, w in enumerate(rows, 1):
        lines.append(f"| {i} | {w['farbe']} | {w['x'] * 100:.1f} | {w['y'] * 100:+.1f} | {w['drehung_grad']:+.0f} | {w['kipp_grad']} | "
                     f"{w['greifer_mm']} | {w['status']} | {w.get('kamera', '-')} | {w['dauer_s']:.0f} | {w.get('kamera_planung_s', 0):.0f} |")
    for c in rest:
        lines.append(f"| - | {c['farbe']} | {c['x'] * 100:.1f} | {c['y'] * 100:+.1f} | | | | nicht versucht: {c['grund'] or 'Lauf angehalten'} | | | |")
    (d / f'lauf_{n}.md').write_text('\n'.join(lines) + '\n', encoding='utf-8')
    csv = d / 'testreihe.csv'
    new = not csv.exists()
    with open(csv, 'a', encoding='utf-8') as f:
        if new:
            f.write('lauf;nr;farbe;x_cm;y_cm;drehung_grad;kipp_grad;greifer_mm;ergebnis;kamera;dauer_s;vel;speed\n')
        for i, w in enumerate(rows, 1):
            f.write(f"{n};{i};{w['farbe']};{w['x'] * 100:.1f};{w['y'] * 100:.1f};{w['drehung_grad']:.1f};{w['kipp_grad']};"
                    f"{w['greifer_mm']};{w['status']};{w.get('kamera', '')};{w['dauer_s']};{args.vel};{args.speed}\n")
        for c in rest:
            f.write(f"{n};-;{c['farbe']};{c['x'] * 100:.1f};{c['y'] * 100:.1f};;;;nicht versucht: {c['grund'] or 'Lauf angehalten'};;;{args.vel};{args.speed}\n")
    log(f'Testreihe: Lauf {n} -> stufe2/{d.name}/lauf_{n}.md ({ok} von {tries} erfolgreich)')


def parse(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--execute', action='store_true', help='Echter Arm (sonst nur Kamera + Planung)')
    ap.add_argument('--cubes', type=int, default=1, help='Anzahl Wuerfel (1-10)')
    ap.add_argument('--farbe', default=None, choices=['rot', 'gelb', 'gruen', 'blau'])
    ap.add_argument('--frames', type=int, default=5)
    ap.add_argument('--vel', type=float, default=10.0)
    ap.add_argument('--speed', type=int, default=30)
    ap.add_argument('--max-tracking', type=float, default=8.0)
    ap.add_argument('--tolerance', type=float, default=1.0)
    ap.add_argument('--start-tol', type=float, default=4.0)
    ap.add_argument('--grip-time', type=float, default=1.5)
    ap.add_argument('--effort', type=float, default=1.0)
    ap.add_argument('--no-gripper', action='store_true')
    ap.add_argument('--stay', action='store_true')
    ap.add_argument('--objekte', action='store_true', help='Meilenstein 4: beliebige Objekte ueber das Tiefenbild (statt farbiger Wuerfel)')
    ap.add_argument('--testreihe', action='store_true', help='Ergebnis als Lauf der Testreihe festhalten (stufe2/testreihe/)')
    a = ap.parse_args(argv)
    a.vel = max(1.0, min(20.0, a.vel))
    a.speed = max(1, min(60, a.speed))
    a.cubes = max(1, min(10, a.cubes))
    a.effort = max(0.2, min(3.0, a.effort))
    return a


def main(argv=None):
    args = parse(argv)
    cal = sc.load_calibration(CAL)
    report = {'time_utc': datetime.now(timezone.utc).isoformat(), 'args': vars(args), 'completed': False,
              'segments': [], 'gripper': []}
    print('REALE ROBOTERBEWEGUNG - Stufe 2.' if args.execute else 'Nur Kamera + Planung, keine Bewegung.')
    cam = bus = None
    code = 0
    try:
        cam = Camera()
        if not args.execute:
            look(cam, cal, args, print, 'vorschau_' + datetime.now().strftime('%Y%m%d_%H%M%S'))
            report['completed'] = True
        else:
            import go_zero as gz
            bus = gz.GsUsbBus()
            run(gz.Robot(bus), cam, cal, args, report)
    except (Exception, KeyboardInterrupt) as exc:
        report['error'] = str(exc) or 'Strg+C'
        print('GESTOPPT:', report['error'])
        if args.execute:
            print('Keine weiteren Ziele. Arm haelt die letzte Zielposition.')
        code = 2
    finally:
        if bus is not None:
            report['bus'] = dict(bus.stats)
            bus.close()
        if cam is not None:
            cam.close()
        if args.execute and args.testreihe and report.get('wuerfel') is not None:
            try:
                write_testreihe(report, args)
            except Exception as exc:          # Protokoll darf den Lauf nicht verlieren
                print('Testreihe konnte nicht geschrieben werden:', exc)
        if args.execute:
            d = ROOT / 'reports-history'
            d.mkdir(exist_ok=True)
            (d / (datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ') + '-stufe2.json')).write_text(
                json.dumps(report, indent=1), encoding='utf-8')
    return code


if __name__ == '__main__':
    sys.exit(main())
