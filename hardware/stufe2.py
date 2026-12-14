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

    def snapshot(self, n=10):
        depths, color = [], None
        for _ in range(n):
            fs = self.align.process(self.pipe.wait_for_frames(5000))
            d, c = fs.get_depth_frame(), fs.get_color_frame()
            if d and c:
                depths.append(np.asanyarray(d.get_data()).astype(np.float32) * self.scale)
                color = np.asanyarray(c.get_data()).copy()
        import warnings
        st = np.stack(depths)
        st[st == 0] = np.nan
        with warnings.catch_warnings():
            warnings.simplefilter('ignore', RuntimeWarning)       # Pixel ohne Tiefe in allen Bildern
            depth = np.nan_to_num(np.nanmedian(st, axis=0), nan=0.0)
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
        col = (0, 200, 0) if c is target else (255, 255, 255)
        cv2.circle(img, (u, v), 22, col, 2, cv2.LINE_AA)
        txt = f"{i + 1} {c['farbe']} x{c['x'] * 100:.1f} y{c['y'] * 100:+.1f} h{c['hoehe'] * 1000:.0f}mm"
        cv2.putText(img, txt, (u + 26, v + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.putText(img, txt, (u + 26, v + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1, cv2.LINE_AA)
    if target is not None and plan and 'yaw_grad' in plan:
        a = math.radians(plan['yaw_grad'])
        d = np.array([math.cos(a), math.sin(a), 0]) * 0.03
        p0 = np.array([target['x'], target['y'], target['oben_z']])
        e = proj([p0 - d, p0 + d])
        cv2.line(img, tuple(e[0]), tuple(e[1]), (0, 200, 0), 3, cv2.LINE_AA)   # Schliessrichtung der Backen
    cv2.imwrite(str(path), img, [cv2.IMWRITE_JPEG_QUALITY, 90])


def look(cam, cal, args, log, tag):
    color, depth = cam.snapshot(args.frames)
    cubes, plane = sc.detect(cal, color, depth)
    plans = []
    target = tplan = None
    for c in cubes:
        if args.farbe and c['farbe'] != args.farbe:
            plans.append({'fehler': 'andere Farbe'})
            continue
        p = sc.plan_pick(c, cal, plane)
        plans.append(p)
        if target is None and 'fehler' not in p:
            target, tplan = c, p
    log(f"Kamera: {len(cubes)} Wuerfel, Brett {plane[2] * 1000:+.1f} mm + Neigung "
        f"{math.degrees(math.atan(plane[0])):.2f}/{math.degrees(math.atan(plane[1])):.2f} Grad")
    for i, (c, p) in enumerate(zip(cubes, plans)):
        log(f"  {i + 1} {c['farbe']:<6} x {c['x'] * 100:5.1f} cm  y {c['y'] * 100:+5.1f} cm  Hoehe {c['hoehe'] * 1000:4.1f} mm  "
            f"Drehung {c['drehung_grad']:+5.1f} Grad  -> {p.get('fehler') or 'greifbar'}")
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
    if max(abs(c - h) for c, h in zip(cur, sc.HOME)) > 1.0:
        mt.move(r, args, stats, report, 'Freifahren (J2/J3)', [cur[0], sc.HOME[1], sc.HOME[2], cur[3], cur[4], cur[5]], log)
        mt.move(r, args, stats, report, 'Ausgangspose', sc.HOME, log)
    report['wuerfel'] = []
    for n in range(args.cubes):
        if STOP_FILE.exists():
            log('Anhalten angefordert.')
            break
        tag = datetime.now().strftime('%Y%m%d_%H%M%S')
        cubes, plane, target, plan = look(cam, cal, args, log, tag)
        resync(r)                      # waehrend Kamera/Planung wurde nicht gelesen
        if target is None:
            log('Kein greifbarer Wuerfel (mehr).')
            break
        log(f"=== Wuerfel {target['farbe']} bei x {target['x'] * 100:.1f} / y {target['y'] * 100:+.1f} cm, "
            f"Backen {plan['yaw_grad']:+.0f} Grad, gekippt {plan['kipp_grad']} Grad, "
            f"Fingerspitzen {plan['abstand_absenken_mm']:.0f} mm ueber dem Brett ===")
        zh.grip(r, args, report, 'auf', round(sc.OPEN_MM * 1000), log)
        mt.move(r, args, stats, report, 'Zwischenpose', sc.HUB, log)
        zh.play(r, args, stats, report, 'Anfahren', to_mdeg(plan['anfahren']), log)
        zh.play(r, args, stats, report, 'Absenken', to_mdeg(plan['absenken']), log)
        meas = zh.grip(r, args, report, 'zu', round(sc.CLOSE_MM * 1000), log)
        zh.play(r, args, stats, report, 'Anheben', to_mdeg(plan['anheben']), log)
        zh.play(r, args, stats, report, 'Zurueck', to_mdeg(plan['zurueck']), log)
        got = args.no_gripper or (meas is not None and meas >= sc.MIN_GRIP_MM)
        if got:
            mt.move(r, args, stats, report, 'Ablage links', sc.DROP, log)
            zh.grip(r, args, report, 'loslassen', round(sc.OPEN_MM * 1000), log)
            mt.move(r, args, stats, report, 'Zwischenpose', sc.HUB, log)
        mt.move(r, args, stats, report, 'Ausgangspose', sc.HOME, log)
        status = 'abgelegt' if got else 'verfehlt'
        report['wuerfel'].append({'farbe': target['farbe'], 'x': target['x'], 'y': target['y'], 'hoehe': target['hoehe'],
                                  'drehung_grad': target['drehung_grad'], 'kipp_grad': plan['kipp_grad'], 'greifer_mm': meas, 'status': status, 'bild': f'{tag}.jpg'})
        log(f'=== {status} (Greifer {meas} mm) ===')
        if not got:
            log('Nichts gegriffen: Abbruch, Bild in stufe2/ pruefen.')
            break
    if not args.stay:
        mt.move(r, args, stats, report, 'Zusammenfalten (Null)', [0, 0, 0, 0, 0, 0], log)
    report['completed'] = True


def parse(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--execute', action='store_true', help='Echter Arm (sonst nur Kamera + Planung)')
    ap.add_argument('--cubes', type=int, default=1, help='Anzahl Wuerfel (1-10)')
    ap.add_argument('--farbe', default=None, choices=['rot', 'gelb', 'gruen', 'blau'])
    ap.add_argument('--frames', type=int, default=10)
    ap.add_argument('--vel', type=float, default=10.0)
    ap.add_argument('--speed', type=int, default=30)
    ap.add_argument('--max-tracking', type=float, default=8.0)
    ap.add_argument('--tolerance', type=float, default=1.0)
    ap.add_argument('--start-tol', type=float, default=4.0)
    ap.add_argument('--grip-time', type=float, default=1.5)
    ap.add_argument('--effort', type=float, default=1.0)
    ap.add_argument('--no-gripper', action='store_true')
    ap.add_argument('--stay', action='store_true')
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
        if args.execute:
            d = ROOT / 'reports-history'
            d.mkdir(exist_ok=True)
            (d / (datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ') + '-stufe2.json')).write_text(
                json.dumps(report, indent=1), encoding='utf-8')
    return code


if __name__ == '__main__':
    sys.exit(main())
