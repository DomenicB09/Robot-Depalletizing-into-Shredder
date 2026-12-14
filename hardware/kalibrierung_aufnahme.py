"""Einmessen Kamera <-> Roboter, Teil 1: Daten aufnehmen (Auswertung: kalibrierung_auswerten.py).

Der Arm faehrt die offline geplanten Posen aus kalibrierung/kalib_posen.json an (Greifer nach unten,
Fingerspitzen mind. 5 cm ueber dem Brett, alle Fahrten vorab auf Abstand geprueft). In jeder Pose
haelt er still, die Kamera nimmt mehrere Bilder auf und sucht die AprilTags (Greifer + Referenz).
Gespeichert werden je Pose: gemessene Gelenkwinkel, die vom Arm gemeldete Endpose (0x2A2-0x2A4),
die Markerecken in Pixeln und ein Bild.

  python kalibrierung_aufnahme.py            # Probe ohne Arm: nur Kamera, Referenzmarker zaehlen
  python kalibrierung_aufnahme.py --execute  # echter Arm

Strg+C ist KEIN Not-Halt. Anhalten nach der laufenden Pose: Datei fernstart/anhalten anlegen.
"""
import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import struct
import sys

import go_zero as gz
import motor_test as mt

ROOT = Path(__file__).resolve().parent
KAL = ROOT / 'kalibrierung'
POSES = KAL / 'kalib_posen.json'
CONFIG = KAL / 'marker_config.json'
STOP_FILE = ROOT / 'fernstart' / 'anhalten'
HOME = mt.SAFE


def load_markers():
    cfg = json.loads(CONFIG.read_text(encoding='utf-8'))
    return {int(k): ('greifer', v) for k, v in cfg['greifer'].items()} | \
           {int(k): ('referenz', v) for k, v in cfg['referenz'].items()}


class Camera:
    def __init__(self):
        import cv2
        import numpy as np
        import pyrealsense2 as rs
        self.cv2, self.np, self.rs = cv2, np, rs
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        params.adaptiveThreshWinSizeMin, params.adaptiveThreshWinSizeMax, params.adaptiveThreshWinSizeStep = 3, 53, 4
        params.polygonalApproxAccuracyRate = 0.05      # schraeg gesehene kleine Marker (Einmessen 1: 8 von 18 verpasst)
        self.det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), params)
        self.pipe = rs.pipeline()
        cfg = rs.config()
        cfg.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8, 15)
        cfg.enable_stream(rs.stream.depth, 1280, 720, rs.format.z16, 15)
        prof = self.pipe.start(cfg)
        self.align = rs.align(rs.stream.color)
        i = prof.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        self.intr = {'width': i.width, 'height': i.height, 'fx': i.fx, 'fy': i.fy, 'ppx': i.ppx, 'ppy': i.ppy,
                     'model': str(i.model), 'coeffs': list(i.coeffs)}
        dev = prof.get_device()
        self.info = {k: dev.get_info(getattr(rs.camera_info, k)) for k in ('name', 'serial_number', 'firmware_version')}
        for _ in range(30):
            self.pipe.wait_for_frames(5000)

    def poll(self):
        fs = self.pipe.poll_for_frames()
        if not fs:
            return None
        fs = self.align.process(fs)
        c, d = fs.get_color_frame(), fs.get_depth_frame()
        if not c or not d:
            return None
        img = self.np.asanyarray(c.get_data()).copy()
        self.last_depth = self.np.asanyarray(d.get_data()).copy()
        corners, ids, _ = self.det.detectMarkers(self.cv2.cvtColor(img, self.cv2.COLOR_BGR2GRAY))
        tags = {}
        if ids is not None:
            for cn, tid in zip(corners, self.np.ravel(ids)):
                pts = cn.reshape(4, 2)
                u, v = pts.mean(axis=0)
                tags[int(tid)] = {'ecken': pts.round(2).tolist(),
                                  'tiefe_m': round(float(d.get_distance(int(u), int(v))), 4)}
        return img, tags

    def save(self, img, path):
        self.cv2.imwrite(str(path), img, [self.cv2.IMWRITE_JPEG_QUALITY, 90])

    def close(self):
        self.pipe.stop()


def end_pose(latest):
    """Vom Arm gemeldete Endpose: x, y, z [mm], rx, ry, rz [Grad] oder None."""
    try:
        x, y = struct.unpack('>ii', latest[0x2A2])
        z, rx = struct.unpack('>ii', latest[0x2A3])
        ry, rz = struct.unpack('>ii', latest[0x2A4])
    except KeyError:
        return None
    return [x / 1000, y / 1000, z / 1000, rx / 1000, ry / 1000, rz / 1000]


def capture(r, cam, n, timeout, hold_target):
    """n Kamerabilder aufnehmen, waehrend der Arm still steht. Gibt Messung + letztes Bild zurueck."""
    shots, img = [], None
    t_end = r.clock() + timeout if r else None
    while len(shots) < n:
        if r is not None:
            if r.clock() > t_end:
                break
            r.send_target(hold_target)
            r.read_for(0.03)
        got = cam.poll()
        if got is None:
            if r is None:
                import time
                time.sleep(0.02)
            continue
        img, tags = got
        shot = {'tags': tags}
        if r is not None:
            shot['gelenke_mgrad'] = r.angles()
            shot['endpose'] = end_pose(r.latest)
        shots.append(shot)
    return shots, img


def summarize(shots, markers):
    seen = {}
    for s in shots:
        for tid in s['tags']:
            seen[tid] = seen.get(tid, 0) + 1
    grip = sorted(t for t in seen if markers.get(t, ('?',))[0] == 'greifer')
    ref = sorted(t for t in seen if markers.get(t, ('?',))[0] == 'referenz')
    return grip, ref, seen


def run(r, cam, args, data, log=print):
    markers = load_markers()
    poses = json.loads(POSES.read_text(encoding='utf-8'))['posen']
    out = KAL / data['ordner']
    out.mkdir(parents=True, exist_ok=True)
    shots, img = capture(None, cam, args.frames, 6.0, None)
    grip, ref, _ = summarize(shots, markers)
    data['start'] = {'shots': shots}
    if img is not None:
        cam.save(img, out / 'start.jpg')
        if getattr(cam, 'last_depth', None) is not None:      # fuer die Grundplatten-Ebene in der Auswertung
            import numpy as np
            np.save(out / 'start_tiefe_mm.npy', cam.last_depth)
    log(f'Start: Referenzmarker {ref}, Greifermarker {grip or "-"}')
    if len(ref) < 2:
        raise gz.StopError(f'Nur {len(ref)} Referenzmarker im Bild (mind. 2). Live-Bild pruefen.')
    if r is None:
        log('Probe ohne Arm fertig.')
        return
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
    seg = {'segments': []}
    cur = [round(a / 1000, 3) for a in gz.clamp_sdk(r.angles())]
    if max(abs(c - h) for c, h in zip(cur, HOME)) > 1.0:
        mt.move(r, args, stats, seg, 'Freifahren (J2/J3)', [cur[0], HOME[1], HOME[2], cur[3], cur[4], cur[5]], log)
        mt.move(r, args, stats, seg, 'Ausgangspose', HOME, log)
    data['posen'] = []
    hub = next(p for p in poses if not p['name'].startswith('Pose'))
    for p in poses:
        if STOP_FILE.exists():
            log('Anhalten angefordert, zurueck ueber die Zwischenpose.')
            mt.move(r, args, stats, seg, hub['name'], hub['deg'], log)
            break
        mt.move(r, args, stats, seg, p['name'], p['deg'], log)
        if not p['name'].startswith('Pose'):
            continue
        r.read_for(args.settle)
        shots, img = capture(r, cam, args.frames, 6.0, [round(v * 1000) for v in p['deg']])
        g, rf, seen = summarize(shots, markers)
        log(f'  {p["name"]}: Greifer {g or "-"} ({max([seen[t] for t in g], default=0)}/{len(shots)} Bilder), Referenz {rf}')
        if img is not None:
            cam.save(img, out / f'{p["name"].replace(" ", "_").lower()}.jpg')
        data['posen'].append({'name': p['name'], 'soll_grad': p['deg'], 'shots': shots})
    if not args.stay:
        mt.move(r, args, stats, seg, 'Ausgangspose', HOME, log)
        mt.move(r, args, stats, seg, 'Zusammenfalten (Null)', [0, 0, 0, 0, 0, 0], log)
    data['fahrten'] = seg['segments']
    good = sum(1 for p in data['posen'] if summarize(p['shots'], markers)[0])
    log(f'FERTIG: Greifermarker in {good} von {len(data["posen"])} Posen gesehen.')
    data['completed'] = True


def parse(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--execute', action='store_true', help='Echter Arm (sonst nur Kamera-Probe)')
    ap.add_argument('--frames', type=int, default=20, help='Bilder je Pose')
    ap.add_argument('--settle', type=float, default=1.5, help='Wartezeit nach dem Anfahren in s')
    ap.add_argument('--vel', type=float, default=10.0, help='Gelenkgeschwindigkeit Grad/s (max 20)')
    ap.add_argument('--speed', type=int, default=30, help='MOVE_J-Geschwindigkeit in %% (max 60)')
    ap.add_argument('--max-tracking', type=float, default=8.0)
    ap.add_argument('--tolerance', type=float, default=0.5)
    ap.add_argument('--stay', action='store_true', help='Am Ende in Ausgangspose bleiben')
    a = ap.parse_args(argv)
    a.vel = max(1.0, min(20.0, a.vel))
    a.speed = max(1, min(60, a.speed))
    return a


def main(argv=None, camera_factory=Camera, bus_factory=None):
    args = parse(argv)
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    data = {'time_utc': datetime.now(timezone.utc).isoformat(), 'args': vars(args), 'completed': False,
            'ordner': f'aufnahme_{stamp}'}
    print('REALE ROBOTERBEWEGUNG - Einmessen.' if args.execute else 'Kamera-Probe ohne Arm.')
    cam = bus = None
    code = 0
    try:
        cam = camera_factory()
        data['kamera'] = {'intrinsik': cam.intr, 'info': cam.info}
        robot = None
        if args.execute:
            bus = (bus_factory or gz.GsUsbBus)()
            robot = gz.Robot(bus)
        run(robot, cam, args, data)
        if not args.execute:
            data['completed'] = True
    except (Exception, KeyboardInterrupt) as exc:
        data['error'] = str(exc) or 'Strg+C'
        print('GESTOPPT:', data['error'])
        if args.execute:
            print('Keine weiteren Ziele. Arm haelt die letzte Zielposition.')
        code = 2
    finally:
        if bus is not None:
            data['bus'] = dict(getattr(bus, 'stats', {}))
            bus.close()
        if cam is not None:
            cam.close()
        out = KAL / data['ordner']
        out.mkdir(parents=True, exist_ok=True)
        (out / 'daten.json').write_text(json.dumps(data), encoding='utf-8')
        (KAL / 'letzte_aufnahme.txt').write_text(data['ordner'], encoding='utf-8')
        print('Daten:', out.relative_to(ROOT))
    return code


if __name__ == '__main__':
    sys.exit(main())
