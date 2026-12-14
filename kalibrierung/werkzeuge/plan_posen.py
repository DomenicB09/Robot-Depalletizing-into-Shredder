"""Erzeugt die Einmess-Posen (Gelenkwinkel) offline und prueft Abstand zum Brett entlang aller Fahrten."""
import itertools, json, math
import numpy as np
from piper_kin import fk, LIMITS_DEG
from posen import orient, pose_for, solve, clearance, tag_point

SAFE = np.radians([0, 30, -60, 0, 0, 0])
CAM = np.array([0.39, 0.03, 0.76])           # aus Einmessen 1 (14.12.), nur zum Vorsortieren
MIN_CLEAR = 0.045


def visible(T):
    p = tag_point(T)
    d = CAM - p
    tv = (CAM[0] - p[0]) / d[2]          # Richtung Roboter = Bildunterkante
    tu = abs(d[1]) / d[2]
    n = -T[:3, 2]                          # Marker-Normale (Plattenrueckseite)
    ang = math.degrees(math.acos(max(-1, min(1, n @ d / np.linalg.norm(d)))))
    return abs(tv) < 0.30 and tu < 0.55 and ang < 35, ang


def path_ok(qa, qb, n=25):
    return min(clearance(qa + (qb - qa) * s) for s in np.linspace(0, 1, n))


cands = []
for x, y, z, tilt, yaw in itertools.product((0.24, 0.28, 0.32, 0.36, 0.40, 0.44, 0.48), (-0.12, -0.04, 0.04, 0.12),
                                            (0.10, 0.12), (0, 12, 24), (-50, -20, 10, 40)):
    T = pose_for((x, y, z), orient(tilt, 0, yaw))
    q = solve(T)
    if q is None:
        continue
    vis, ang = visible(fk(q))
    c = clearance(q)
    if vis and c >= MIN_CLEAR:
        cands.append(dict(x=x, y=y, z=z, tilt=tilt, yaw=yaw, q=q, ang=ang, clear=c))
print('Kandidaten', len(cands))
# Auswahl: Vielfalt in yaw/tilt/x/y, gierig nach maximaler Verschiedenheit
def feat(c):
    return np.array([c['x'] * 10, c['y'] * 10, c['z'] * 20, c['tilt'] / 12, c['yaw'] / 35])
sel = [min(cands, key=lambda c: abs(c['x'] - 0.34) + abs(c['y']) + c['tilt'] + abs(c['yaw']))]
while len(sel) < 28:
    best = max((c for c in cands if c not in sel), key=lambda c: min(np.linalg.norm(feat(c) - feat(s)) for s in sel))
    sel.append(best)
# Reihenfolge: naechster Nachbar im Gelenkraum
order = [sel.pop(0)]
while sel:
    nxt = min(sel, key=lambda c: np.max(np.abs(c['q'] - order[-1]['q'])))
    sel.remove(nxt); order.append(nxt)
# Uebergang SAFE -> erste Pose ueber Zwischenpose (Greifer nach unten, 25 cm hoch geht nicht -> pruefen)
hub = None
for hq in (np.radians([0, 60, -90, 0, 40, 0]), np.radians([0, 75, -100, 0, 55, 0])):
    if path_ok(SAFE, hq) >= 0.05 and path_ok(hq, order[0]['q']) >= MIN_CLEAR:
        hub = hq; break
print('Zwischenpose', None if hub is None else np.degrees(hub).round(1))
seq = [('Zwischenpose', hub)] + [(f'Pose {i + 1:02d}', c['q']) for i, c in enumerate(order)] + [('Zwischenpose (zurueck)', hub)]
worst = 1.0; prev = SAFE
for name, q in seq:
    w = path_ok(prev, q); worst = min(worst, w)
    if w < MIN_CLEAR:
        print('ZU NAH:', name, round(w, 3))
    prev = q
w = path_ok(prev, SAFE); worst = min(worst, w)
print('kleinster Abstand ueber Brett/Platte entlang aller Fahrten [m]:', round(worst, 3))
for i, c in enumerate(order):
    print(f"Pose {i+1:02d} TCP ({c['x']:.2f},{c['y']:+.2f},{c['z']:.2f}) kipp {c['tilt']:2d} dreh {c['yaw']:+3d}  "
          f"Markerwinkel {c['ang']:4.1f}  Abstand {c['clear']*100:4.1f} cm  q={np.degrees(c['q']).round(1).tolist()}")
out = {'erzeugt': 'plan_posen.py (Offline, PiPER-DH aus piper_sdk, Brett grosszuegig)',
       'min_abstand_m': round(worst, 3),
       'posen': [{'name': n, 'deg': [round(float(v), 2) for v in np.degrees(q)]} for n, q in seq]}
json.dump(out, open('kalib_posen.json', 'w'), indent=1)
