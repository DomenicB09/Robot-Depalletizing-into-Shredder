import math, numpy as np
from piper_kin import fk, ik, frames, TCP_OFFSET, LIMITS_DEG

SEED = np.radians([0, 70, -110, 0, 60, 0])   # Arm vorne, Greifer etwa nach unten
TAG_LAT = 0.035      # Marker: ca. 3,5 cm neben der Flanschachse, Richtung -x6
TAG_BACK = 0.0       # auf der Plattenrueckseite (~Flanschebene)


def orient(tilt_deg, tilt_dir_deg, yaw_deg):
    """Greifer nach unten, um tilt_deg in Richtung tilt_dir gekippt; Marker zeigt horizontal nach +x, um yaw gedreht."""
    t, d = math.radians(tilt_deg), math.radians(tilt_dir_deg)
    z6 = np.array([math.sin(t) * math.cos(d), math.sin(t) * math.sin(d), -math.cos(t)])
    y = math.radians(yaw_deg)
    h = np.array([math.cos(y), math.sin(y), 0.0])          # Richtung Marker (Welt)
    x6 = -(h - (h @ z6) * z6); x6 /= np.linalg.norm(x6)
    y6 = np.cross(z6, x6)
    return np.column_stack([x6, y6, z6])


def pose_for(tcp_xyz, R):
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = np.array(tcp_xyz) - TCP_OFFSET * R[:, 2]
    return T


def tag_point(T):
    return T[:3, 3] - TAG_LAT * T[:3, 0] - TAG_BACK * T[:3, 2]


def body_points(q, n=6):
    """Punkte entlang der Glieder + Fingerspitzen (fuer Kollisionspruefung)."""
    Fs = frames(q)
    pts = [np.array([0, 0, 0.123])] + [F[:3, 3] for F in Fs]
    out = []
    for p, r in zip(pts, pts[1:]):
        for s in np.linspace(0, 1, n):
            out.append(p + (r - p) * s)
    T = Fs[-1]
    for s in np.linspace(0, 1, n):
        out.append(T[:3, 3] + 0.14 * s * T[:3, 2])            # Greifer bis Fingerspitzen
    for side in (-1, 1):                                         # Greiferplatte +-6 cm
        out.append(T[:3, 3] + side * 0.06 * T[:3, 0])
    return np.array(out)


BRETT = dict(x=(0.12, 0.75), y=(-0.52, 0.52), top=0.028)   # nach Einmessen 1: Brett ab ca. 0,20 m


def clearance(q):
    """Kleinster Abstand (z) der Koerperpunkte ueber Brett bzw. Roboterplatte (nur Punkte vor dem Fuss)."""
    P = body_points(q)
    worst = 1.0
    for p in P:
        if np.hypot(p[0], p[1]) < 0.09:      # im Bereich des Fusses selbst
            continue
        floor = BRETT['top'] if BRETT['x'][0] <= p[0] <= BRETT['x'][1] and BRETT['y'][0] <= p[1] <= BRETT['y'][1] else 0.0
        worst = min(worst, p[2] - floor)
    return worst

SEEDS = [np.radians(s) for s in ([0, 70, -110, 0, 60, 0], [0, 100, -80, 0, 70, 0], [0, 50, -130, 0, 50, 0],
                                 [0, 90, -120, 0, 40, 0], [0, 120, -60, 0, 60, 0], [0, 60, -90, 0, 30, 0])]


def solve(T, seed=None):
    best = None
    for s in ([seed] if seed is not None else []) + SEEDS:
        s = np.array(s, float).copy()
        s[0] = math.atan2(T[1, 3], T[0, 3])
        q = ik(T, s)
        if q is not None and (best is None or abs(q[5]) < abs(best[5])):
            best = q
    return best
