"""Live-Bild der RealSense mit Marker-Erkennung (AprilTag 36h11).

Gruen umrandet = Marker erkannt (mit ID und Rolle). Unten die Statuszeile.
Tasten: S = Bild speichern (kamera/live_<zeit>.png), T = Tiefenbild ein/aus, Q oder Esc = beenden.
Bewegt den Roboter nicht. Solange dieses Fenster offen ist, koennen andere Programme die Kamera nicht nutzen.
"""
from datetime import datetime
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parent
CONFIG = ROOT / 'kalibrierung' / 'marker_config.json'
EDGE_PX = 15          # Marker naeher am Bildrand gilt als "zu knapp"


def load_roles():
    roles = {}
    try:
        cfg = json.loads(CONFIG.read_text(encoding='utf-8'))
    except (OSError, ValueError):
        return roles
    for group, name in (('greifer', 'Greifer'), ('referenz', 'Referenz')):
        for tid, size in cfg.get(group, {}).items():
            roles[int(tid)] = (name, float(size))
    return roles


def annotate(img, corners, ids, roles, cv2, np):
    """Zeichnet Marker und Statuszeile in img (BGR, wird veraendert). Gibt Statustext zurueck."""
    h, w = img.shape[:2]
    seen_ref, seen_grip, warn = [], [], []
    if ids is not None:
        for c, tid in zip(corners, ids.ravel()):
            pts = c.reshape(4, 2)
            role = roles.get(int(tid))
            knapp = (pts[:, 0].min() < EDGE_PX or pts[:, 1].min() < EDGE_PX or
                     pts[:, 0].max() > w - EDGE_PX or pts[:, 1].max() > h - EDGE_PX)
            color = (0, 200, 255) if knapp else (0, 200, 0)
            cv2.polylines(img, [pts.astype(np.int32)], True, color, 3, cv2.LINE_AA)
            label = f'ID {tid}' + (f' {role[0]} {role[1]*1000:.0f}mm' if role else ' (unbekannt)')
            x, y = min(int(pts[:, 0].min()), w - 290), int(pts[:, 1].min()) - 8
            cv2.putText(img, label, (x, max(y, 18)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4, cv2.LINE_AA)
            cv2.putText(img, label, (x, max(y, 18)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2, cv2.LINE_AA)
            if knapp:
                warn.append(int(tid))
            if role and role[0] == 'Referenz':
                seen_ref.append(int(tid))
            elif role:
                seen_grip.append(int(tid))
    ref_all = sorted(t for t, r in roles.items() if r[0] == 'Referenz')
    text = (f'Referenz: {len(seen_ref)}/{len(ref_all)} {sorted(seen_ref)}   '
            f'Greifer: {sorted(seen_grip) or "-"}')
    if warn:
        text += f'   ZU NAH AM RAND: {sorted(warn)}'
    cv2.rectangle(img, (0, h - 34), (w, h), (0, 0, 0), -1)
    cv2.putText(img, text + '   [S] speichern [T] Tiefe [Q] Ende', (10, h - 11),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
    return text


def main():
    try:
        import cv2
        import numpy as np
        import pyrealsense2 as rs
    except ImportError as exc:
        print(f'FEHLT: {exc.name}. Erst den Auftrag kamera_setup ausfuehren.', flush=True)
        return 2
    roles = load_roles()
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11))
    pipe = rs.pipeline()
    cfg = rs.config()
    cfg.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8, 15)
    cfg.enable_stream(rs.stream.depth, 1280, 720, rs.format.z16, 15)
    try:
        pipe.start(cfg)
    except RuntimeError as exc:
        print(f'Kamera laesst sich nicht oeffnen ({exc}). Laeuft schon ein anderes Kamera-Programm?', flush=True)
        return 3
    align = rs.align(rs.stream.color)
    colorizer = rs.colorizer()
    show_depth = False
    win = 'PiPER Kamera (Q = Ende)'
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win, 1280, 720)
    last = ''
    try:
        while True:
            fs = align.process(pipe.wait_for_frames(5000))
            c = fs.get_color_frame()
            if not c:
                continue
            img = np.asanyarray(c.get_data()).copy()
            gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            corners, ids, _ = detector.detectMarkers(gray)
            if show_depth and fs.get_depth_frame():
                dep = np.asanyarray(colorizer.colorize(fs.get_depth_frame()).get_data())
                img = cv2.addWeighted(img, 0.4, cv2.cvtColor(dep, cv2.COLOR_RGB2BGR), 0.6, 0)
            cx, cy = img.shape[1] // 2, img.shape[0] // 2
            cv2.drawMarker(img, (cx, cy), (255, 255, 255), cv2.MARKER_CROSS, 30, 1)
            text = annotate(img, corners, ids, roles, cv2, np)
            if text != last:
                print(text, flush=True)
                last = text
            cv2.imshow(win, img)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord('q'), ord('Q'), 27) or cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1:
                break
            if key in (ord('t'), ord('T')):
                show_depth = not show_depth
            if key in (ord('s'), ord('S')):
                out = ROOT / 'kamera'
                out.mkdir(exist_ok=True)
                name = out / f'live_{datetime.now():%Y%m%d_%H%M%S}.png'
                cv2.imwrite(str(name), img)
                print(f'Gespeichert: {name.relative_to(ROOT)}', flush=True)
    finally:
        pipe.stop()
        cv2.destroyAllWindows()
    return 0


if __name__ == '__main__':
    sys.exit(main())
