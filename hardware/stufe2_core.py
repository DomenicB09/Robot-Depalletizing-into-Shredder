"""Stufe 2, Kern ohne Hardware: Wuerfel im Kamerabild finden, in Roboterkoordinaten umrechnen,
Greifbahn planen und auf Abstand pruefen. Nur numpy (laeuft auf dem Roboter-PC und im Test)."""
import json
import math
from pathlib import Path

import numpy as np

import piper_kin as pk

CUBE = 0.025                 # Kantenlaenge der Schaumstoffwuerfel [m]
FINGER_BELOW_TCP = 0.02      # Fingerspitzen liegen ca. 2 cm unter dem TCP (Ziel 1: 1,7 cm)
GRASP_CLEAR = 0.010          # Fingerspitzen beim Greifen so weit ueber dem Brett
PRE_ABOVE = 0.05             # Anfahrpunkt ueber dem Greifpunkt (senkrecht geht nur bis TCP-Hoehe ~12 cm)
HUB = [0, 60, -90, 0, 40, 0]          # Zwischenpose (Greifer waagerecht, TCP 53 cm hoch), Einmessen gepr.
DROP = [90, 60, -90, 0, 40, 0]        # Ablage: 90 Grad links (+y), Wuerfel faellt aus ca. 50 cm
HOME = [0, 30, -60, 0, 0, 0]
OPEN_MM = 50.0
CLOSE_MM = 18.0              # Schaumstoff 25 mm -> wird leicht zusammengedrueckt
MIN_GRIP_MM = 12.0           # schliesst der Greifer weiter, war kein Wuerfel drin
SEEDS = [np.radians(s) for s in ([0, 100, -75, 0, 65, 0], [0, 70, -110, 0, 60, 0], [0, 120, -100, 0, 60, 0],
                                 [0, 90, -60, 0, 60, 0], [0, 110, -90, 0, 50, 0])]


def load_calibration(path):
    k = json.loads(Path(path).read_text(encoding='utf-8'))
    return {'T_bc': np.array(k['T_base_cam']), 'intr': k['intrinsik'],
            'off': np.radians(k.get('gelenk_nullpunkt_korrektur_grad', [0] * 6))}


# ---------------------------------------------------------------- Erkennung
def rgb_to_hs(img):
    f = img.astype(np.float32) / 255.0
    mx, mn = f.max(-1), f.min(-1)
    s = np.where(mx > 0, (mx - mn) / np.maximum(mx, 1e-6), 0)
    r, g, b = f[..., 0], f[..., 1], f[..., 2]
    d = np.maximum(mx - mn, 1e-6)
    h = np.where(mx == r, ((g - b) / d) % 6, np.where(mx == g, (b - r) / d + 2, (r - g) / d + 4)) * 60
    return h, s, mx


def label(mask):
    """Zusammenhaengende Gebiete (4er-Nachbarschaft), ohne scipy/opencv."""
    lab = np.zeros(mask.shape, np.int32)
    n = 0
    H, W = mask.shape
    for y0, x0 in zip(*np.nonzero(mask)):
        if lab[y0, x0]:
            continue
        n += 1
        stack = [(y0, x0)]
        lab[y0, x0] = n
        while stack:
            y, x = stack.pop()
            for yy, xx in ((y + 1, x), (y - 1, x), (y, x + 1), (y, x - 1)):
                if 0 <= yy < H and 0 <= xx < W and mask[yy, xx] and not lab[yy, xx]:
                    lab[yy, xx] = n
                    stack.append((yy, xx))
    return lab, n


def color_name(h):
    if h < 20 or h >= 330:
        return 'rot'
    if h < 70:
        return 'gelb'
    if h < 170:
        return 'gruen'
    if h < 260:
        return 'blau'
    return 'violett'


def to_base(cal, depth_m):
    K = cal['intr']
    H, W = depth_m.shape
    u, v = np.meshgrid(np.arange(W), np.arange(H))
    P = np.stack([(u - K['ppx']) / K['fx'] * depth_m, (v - K['ppy']) / K['fy'] * depth_m, depth_m], -1)
    T = cal['T_bc']
    B = P @ T[:3, :3].T + T[:3, 3]
    B[depth_m <= 0] = np.nan
    return B


def raycast(cal, us, vs, z):
    """Bildpunkte auf die waagerechte Ebene z (Roboter-KS) zurueckprojizieren."""
    K, T = cal['intr'], cal['T_bc']
    rays = np.stack([(us - K['ppx']) / K['fx'], (vs - K['ppy']) / K['fy'], np.ones_like(us)], -1)
    dirs = rays @ T[:3, :3].T
    t = (z - T[2, 3]) / dirs[:, 2]
    return T[:3, 3] + dirs * t[:, None]


def detect(cal, color_rgb, depth_m, area=(0.15, 0.62, -0.45, 0.45)):
    """Gibt (Wuerfelliste, Brettebene[a,b,c]) zurueck. Ebene: z = a x + b y + c im Roboter-KS."""
    B = to_base(cal, depth_m)
    x, y, z = B[..., 0], B[..., 1], B[..., 2]
    inside = (x > area[0]) & (x < area[1]) & (y > area[2]) & (y < area[3])
    h, s, v = rgb_to_hs(color_rgb)
    board = inside & (s < 0.35) & (z > -0.01) & (z < 0.06)
    pts = B[board][::25]
    A = np.c_[pts[:, 0], pts[:, 1], np.ones(len(pts))]
    zz = pts[:, 2]
    for _ in range(4):                                   # robuste Ebene
        coef = np.linalg.lstsq(A, zz, rcond=None)[0]
        keep = np.abs(zz - A @ coef) < 0.004
        A, zz = A[keep], zz[keep]
    plane = coef
    zb = plane[0] * x + plane[1] * y + plane[2]
    mask = inside & (s > 0.35) & (v > 0.25) & (z - zb > 0.010)
    try:
        import cv2
        n, lab = cv2.connectedComponents(mask.astype(np.uint8), connectivity=4)
        n -= 1
    except ImportError:
        lab, n = label(mask[::2, ::2])                   # halbe Aufloesung reicht
        lab = np.repeat(np.repeat(lab, 2, 0), 2, 1)[:mask.shape[0], :mask.shape[1]] * mask
    cubes = []
    for i in range(1, n + 1):
        m = lab == i
        if m.sum() < 150:
            continue
        P = B[m]
        P = P[~np.isnan(P[:, 2])]
        top = P[P[:, 2] > np.nanmax(P[:, 2]) - 0.006]
        if len(top) < 30:
            continue
        c = np.median(top[:, :2], axis=0)
        ext = np.percentile(top[:, :2], 95, axis=0) - np.percentile(top[:, :2], 5, axis=0)
        if not 0.012 < float(np.max(ext)) < 0.045:       # Oberseite muss zu einem Wuerfel passen
            continue
        top_z = float(np.median(top[:, 2]))
        board_z = float(plane[0] * c[0] + plane[1] * c[1] + plane[2])
        # Lage und Drehung aus dem Farbbild: hellster Teil der Farbflaeche = Oberseite (Seitenflaechen sind
        # dunkler), Pixel auf die Hoehe der Oberseite zurueckprojizieren, kleinstes umschliessendes Rechteck.
        import cv2
        ys, xs = np.nonzero(m)
        vv = v[ys, xs]
        sel = vv >= np.percentile(vv, 40)
        Ptop = raycast(cal, xs[sel].astype(float), ys[sel].astype(float), top_z)
        (cx, cy), (w1, w2), ang = cv2.minAreaRect((Ptop[:, :2] * 1000).astype(np.float32))
        c = np.array([cx, cy]) / 1000.0
        board_z = float(plane[0] * c[0] + plane[1] * c[1] + plane[2])
        yaw = (ang + 45) % 90 - 45
        if not 15 < max(w1, w2) < 40:
            continue
        cubes.append({'farbe': color_name(float(np.median(h[m]))), 'x': float(c[0]), 'y': float(c[1]),
                      'oben_z': top_z, 'brett_z': board_z, 'hoehe': top_z - board_z, 'drehung_grad': float(yaw),
                      'oberseite_mm': [round(float(w1), 1), round(float(w2), 1)],
                      'pixel': [float(np.mean(np.nonzero(m)[1])), float(np.mean(np.nonzero(m)[0]))],
                      'flaeche_px': int(m.sum())})
    cubes.sort(key=lambda c: math.hypot(c['x'], c['y']))
    return cubes, plane


# ---------------------------------------------------------------- Planung
def orient_down(yaw_deg, tilt_deg=0.0, tilt_dir_deg=0.0):
    """Greifer nach unten (optional gekippt). Die Backen bewegen sich entlang y6 (Greiferplatte, aus dem
    Einmessen: Marker an der Plattenkante liegt bei -y6); y6 zeigt in Richtung yaw."""
    t, d = math.radians(tilt_deg), math.radians(tilt_dir_deg)
    z6 = np.array([math.sin(t) * math.cos(d), math.sin(t) * math.sin(d), -math.cos(t)])
    a = math.radians(yaw_deg)
    h = np.array([math.cos(a), math.sin(a), 0.0])
    y6 = h - (h @ z6) * z6
    y6 /= np.linalg.norm(y6)
    return np.column_stack([np.cross(y6, z6), y6, z6])


def flange_for(tcp_xyz, R):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(tcp_xyz) - pk.TCP_OFFSET * R[:, 2]
    return T


def ik_cmd(T, seed, off):
    """IK fuer das echte Modell (Nullpunktkorrektur), gibt Befehlswinkel [rad] oder None."""
    q = pk.ik(T, seed)
    if q is None:
        return None
    return q - off


def body_points(q_true):
    Fs = pk.frames(q_true)
    pts = [np.array([0, 0, 0.123])] + [F[:3, 3] for F in Fs]
    out = [p + (r - p) * s for p, r in zip(pts, pts[1:]) for s in np.linspace(0, 1, 6)]
    T = Fs[-1]
    out += [T[:3, 3] + (pk.TCP_OFFSET + FINGER_BELOW_TCP) * s * T[:3, 2] for s in np.linspace(0, 1, 8)]
    out += [T[:3, 3] + side * 0.06 * T[:3, 1] for side in (-1, 1)]        # Greiferplatte (entlang y6)
    tip = T[:3, 3] + (pk.TCP_OFFSET + FINGER_BELOW_TCP) * T[:3, 2]
    out += [tip + sx * 0.012 * T[:3, 0] + sy * 0.03 * T[:3, 1] for sx in (-1, 1) for sy in (-1, 1)]  # Fingerecken
    return np.array(out)


def clearance(q_cmd, off, plane, area=(0.12, 0.75, -0.52, 0.52)):
    """Kleinster Abstand der Koerperpunkte ueber dem Brett (gemessene Ebene) bzw. der Roboterplatte."""
    P = body_points(np.asarray(q_cmd) + off)
    worst = 1.0
    for p in P:
        if math.hypot(p[0], p[1]) < 0.09:
            continue
        on = area[0] <= p[0] <= area[1] and area[2] <= p[1] <= area[3]
        floor = plane[0] * p[0] + plane[1] * p[1] + plane[2] if on else 0.0
        worst = min(worst, p[2] - floor)
    return worst


def path_clear(qa, qb, off, plane, n=20):
    return min(clearance(qa + (qb - qa) * s, off, plane) for s in np.linspace(0, 1, n))


TILTS = (0, 10, 20, 30, 40)    # Greifer nach vorne kippen, wenn senkrecht nicht reicht


NEIGHBOR_ALONG = 0.055       # Nachbar naeher als das an der Backenachse -> Finger koennten ihn treffen
NEIGHBOR_ACROSS = 0.033


def blocked(cube, yaw_deg, others):
    a = math.radians(yaw_deg)
    ax, ay = math.cos(a), math.sin(a)
    for o in others:
        dx, dy = o['x'] - cube['x'], o['y'] - cube['y']
        along, across = abs(dx * ax + dy * ay), abs(-dx * ay + dy * ax)
        if along < NEIGHBOR_ALONG and across < NEIGHBOR_ACROSS:
            return True
    return False


def plan_pick(cube, cal, plane, others=()):
    """Gelenkbahnen fuer einen Wuerfel. Erst senkrecht, sonst zunehmend gekippt (Fingerspitzen nach aussen,
    Kipprichtung entlang einer Wuerfelflaeche, Backen schliessen waagerecht auf die anderen beiden Flaechen)."""
    off = cal['off']
    if cube['hoehe'] < 0.015 or cube['hoehe'] > 0.04:
        return {'fehler': f"Hoehe {cube['hoehe'] * 1000:.0f} mm passt nicht zu einem 25-mm-Wuerfel"}
    radial = math.degrees(math.atan2(cube['y'], cube['x']))
    hub = np.radians(HUB)
    for tilt in TILTS:
        cands = []
        for k in range(4):
            yaw = cube['drehung_grad'] + 90 * k          # Schliessrichtung der Backen
            tdir = yaw - 90                              # gekippt wird quer dazu, entlang einer Flaeche
            dev = abs((tdir - radial + 180) % 360 - 180)
            if tilt and dev > 50:                        # nur nach aussen kippen
                continue
            if blocked(cube, yaw, others):               # Finger wuerden einen Nachbarn treffen
                continue
            cands.append((dev if tilt else 0, yaw, tdir))
        best = None
        for _, yaw, tdir in sorted(cands):
            R = orient_down(yaw, tilt, tdir)
            gz = cube['brett_z'] + FINGER_BELOW_TCP * math.cos(math.radians(tilt)) + GRASP_CLEAR
            grasp = np.array([cube['x'], cube['y'], gz])
            line = []
            for dz in np.linspace(PRE_ABOVE, 0.0, 6):
                T = flange_for(grasp + [0, 0, dz], R)
                if line:
                    q = ik_cmd(T, line[-1] + off, off)
                else:
                    q = None
                    for sd in SEEDS:
                        sd = sd.copy()
                        sd[0] = math.atan2(grasp[1], grasp[0])
                        q = ik_cmd(T, sd, off)
                        if q is not None:
                            break
                if q is None:
                    break
                line.append(q)
            if len(line) < 6:
                continue
            c_down = min(clearance(q, off, plane) for q in line)
            if c_down < GRASP_CLEAR - 0.004:
                continue
            c_hub = path_clear(hub, line[0], off, plane)
            if c_hub < 0.03:
                continue
            if best is None or abs(line[-1][5]) < abs(best['line'][-1][5]):
                best = {'yaw': yaw, 'line': line, 'c_down': c_down, 'c_hub': c_hub, 'gz': gz, 'tdir': tdir}
        if best is not None:
            line = best['line']
            deg = lambda qs: [[round(float(v), 3) for v in np.degrees(q)] for q in qs]
            return {'yaw_grad': best['yaw'], 'kipp_grad': tilt, 'kipprichtung_grad': best['tdir'], 'greif_z': float(best['gz']),
                    'abstand_absenken_mm': round(best['c_down'] * 1000, 1), 'abstand_anfahrt_cm': round(best['c_hub'] * 100, 1),
                    'anfahren': deg([hub, line[0]]), 'absenken': deg(line), 'anheben': deg(line[::-1]),
                    'zurueck': deg([line[0], hub])}
    if any(blocked(cube, cube['drehung_grad'] + 90 * k, others) for k in range(2)):
        return {'fehler': 'Nachbarwuerfel zu nah (spaeter nochmal)'}
    return {'fehler': 'nicht erreichbar (auch gekippt bis 40 Grad)'}


# ---------------------------------------------------------------- Meilenstein 4: beliebige Objekte
MAX_WIDTH = 0.066          # gemessene Breite; Tiefenbild schaetzt 5-10 mm zu breit, Greifer oeffnet max. 70 mm
MIN_HEIGHT = 0.010         # flache Teile: Fingerspitzen gehen bis 4 mm ueber das Brett
FLAT = 0.018               # darunter gilt ein Teil als flach
FLAT_CLEAR = 0.004
MAX_HEIGHT = 0.150         # hoeher ist kein Teil aus dem Objektsatz (z. B. Hand/Arm im Bild)
INTRUSION_HEIGHT = 0.16    # so etwas im Arbeitsbereich -> warten, nicht greifen
TOP_GRIP = 0.012           # bei hohen Teilen: TCP so weit unter der Oberkante


def blocked_obj(obj, yaw_deg, others, open_m, margin=0.004):
    """Trifft der Greifer (geoeffnete Backen samt Fingern, Draufsicht als Rechteck) ein Nachbarteil?"""
    import cv2
    grip = ((obj['x'] * 1000, obj['y'] * 1000), ((open_m + 0.024) * 1000, 30.0), float(yaw_deg))
    for o in others:
        rect = ((o['x'] * 1000, o['y'] * 1000), ((o['laenge'] + 2 * margin) * 1000, (o['breite'] + 2 * margin) * 1000),
                float(o['drehung_grad']))
        if cv2.rotatedRectangleIntersection(grip, rect)[0] != cv2.INTERSECT_NONE:
            return True
    return False


def plan_grasp(obj, cal, plane, others=()):
    """Wie plan_pick, aber fuer Objekte mit gemessener Grundflaeche (Laenge x Breite) und Hoehe.
    Die Backen schliessen quer zur langen Seite; bei kompakten/runden Teilen sind alle 4 Richtungen erlaubt."""
    off = cal['off']
    W, L, H = obj['breite'], obj['laenge'], obj['hoehe']
    if W > MAX_WIDTH:
        return {'fehler': f'zu breit ({W * 1000:.0f} mm, max. {MAX_WIDTH * 1000:.0f})'}
    if H < MIN_HEIGHT:
        return {'fehler': f'zu flach ({H * 1000:.0f} mm, min. {MIN_HEIGHT * 1000:.0f})'}
    if H > MAX_HEIGHT:
        return {'fehler': f'zu hoch ({H * 1000:.0f} mm): kein Teil, evtl. Hand/Arm im Bild'}
    open_m = min(0.070, W + 0.025)
    clear = FLAT_CLEAR if H < FLAT else GRASP_CLEAR
    radial = math.degrees(math.atan2(obj['y'], obj['x']))
    across = obj['drehung_grad'] + 90                    # Schliessrichtung quer zur langen Seite
    ks = (0, 2) if L > 1.25 * W else (0, 1, 2, 3)
    hub = np.radians(HUB)
    for tilt in TILTS:
        cands = []
        for k in ks:
            yaw = across + 90 * k
            if blocked_obj(obj, yaw, others, open_m):
                continue
            # Kipprichtung: entlang der Flaeche quer zu den Backen (Backen bleiben waagerecht) oder genau nach aussen
            for tdir in ((yaw - 90, yaw + 90, radial) if tilt else (0,)):
                dev = abs((tdir - radial + 180) % 360 - 180)
                if tilt and dev > 60:
                    continue
                cands.append((dev, yaw, tdir))
        best = None
        for _, yaw, tdir in sorted(cands):
            R = orient_down(yaw, tilt, tdir)
            gz = max(obj['brett_z'] + FINGER_BELOW_TCP * math.cos(math.radians(tilt)) + clear,
                     obj['brett_z'] + H - TOP_GRIP)
            grasp = np.array([obj['x'], obj['y'], gz])
            line = []
            for dz in np.linspace(PRE_ABOVE, 0.0, 6):
                T = flange_for(grasp + [0, 0, dz], R)
                q = None
                if line:
                    q = ik_cmd(T, line[-1] + off, off)
                else:
                    for sd in SEEDS:
                        sd = sd.copy()
                        sd[0] = math.atan2(grasp[1], grasp[0])
                        q = ik_cmd(T, sd, off)
                        if q is not None:
                            break
                if q is None:
                    break
                line.append(q)
            if len(line) < 6:
                continue
            c_down = min(clearance(q, off, plane) for q in line)
            if c_down < clear - (0.002 if clear < GRASP_CLEAR else 0.004):
                continue
            c_hub = path_clear(hub, line[0], off, plane)
            if c_hub < 0.03:
                continue
            if best is None or abs(line[-1][5]) < abs(best['line'][-1][5]):
                best = {'yaw': yaw, 'line': line, 'c_down': c_down, 'c_hub': c_hub, 'gz': gz, 'tdir': tdir}
        if best is not None:
            line = best['line']
            deg = lambda qs: [[round(float(v), 3) for v in np.degrees(q)] for q in qs]
            return {'yaw_grad': best['yaw'], 'kipp_grad': tilt, 'kipprichtung_grad': best['tdir'], 'greif_z': float(best['gz']),
                    'oeffnen_mm': round(open_m * 1000), 'abstand_absenken_mm': round(best['c_down'] * 1000, 1),
                    'abstand_anfahrt_cm': round(best['c_hub'] * 100, 1),
                    'anfahren': deg([hub, line[0]]), 'absenken': deg(line), 'anheben': deg(line[::-1]),
                    'zurueck': deg([line[0], hub])}
    if any(blocked_obj(obj, across + 90 * k, others, open_m) for k in ks):
        return {'fehler': 'Nachbar zu nah (spaeter nochmal)'}
    return {'fehler': 'nicht erreichbar (auch gekippt bis 40 Grad)'}
