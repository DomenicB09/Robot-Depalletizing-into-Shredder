"""Greifbereich-Bild mit genau dem Planer aus stufe2_core (gleiche Pruefungen wie am Arm)."""
import sys, json, math
import numpy as np, cv2
from multiprocessing import Pool
import stufe2_core as sc
CAL, COLOR, DEPTH, OUT = sys.argv[1:5]
cal = sc.load_calibration(CAL)
color = np.load(COLOR); depth = np.load(DEPTH).astype(float) / 1000
cubes, plane = sc.detect(cal, color, depth)
STEP = 0.025
cells = [(x, y) for x in np.arange(0.15, 0.575, STEP) for y in np.arange(-0.30, 0.301, STEP)]

def classify(xy):
    x, y = xy
    zb = plane[0] * x + plane[1] * y + plane[2]
    best = 0
    for yaw in (0.0, 45.0):                   # Wuerfel gerade bzw. 45 Grad verdreht: schlechterer Fall zaehlt
        cu = {'x': x, 'y': y, 'brett_z': zb, 'oben_z': zb + sc.CUBE, 'hoehe': sc.CUBE, 'drehung_grad': yaw}
        p = sc.plan_pick(cu, cal, plane)
        cls = 0 if 'fehler' in p else (2 if p['kipp_grad'] == 0 else 1)
        best = cls if yaw == 0.0 else min(best, cls)
    return best

if __name__ == '__main__':
    with Pool(2) as pool:
        res = pool.map(classify, cells)
    img = cv2.cvtColor(color, cv2.COLOR_RGB2BGR)
    K = cal['intr']; Tcb = np.linalg.inv(cal['T_bc'])
    def proj(P):
        Pc = (Tcb[:3, :3] @ np.asarray(P, float).T).T + Tcb[:3, 3]
        return np.c_[K['fx'] * Pc[:, 0] / Pc[:, 2] + K['ppx'], K['fy'] * Pc[:, 1] / Pc[:, 2] + K['ppy']].astype(np.int32)
    ov = img.copy()
    zb = lambda x, y: plane[0] * x + plane[1] * y + plane[2]
    for (x, y), cls in zip(cells, res):
        h = STEP / 2
        sq = proj([[x - h, y - h, zb(x, y)], [x + h, y - h, zb(x, y)], [x + h, y + h, zb(x, y)], [x - h, y + h, zb(x, y)]])
        cv2.fillPoly(ov, [sq], {2: (60, 180, 60), 1: (40, 200, 230), 0: (60, 60, 220)}[cls])
    img = cv2.addWeighted(ov, 0.35, img, 0.65, 0)
    for x in np.arange(0.15, 0.576, 0.05):
        p = proj([[x, -0.3, zb(x, 0)], [x, 0.3, zb(x, 0)]]); cv2.line(img, tuple(p[0]), tuple(p[1]), (255, 255, 255), 1, cv2.LINE_AA)
        t = proj([[x, 0.30, zb(x, 0)]])[0]
        cv2.putText(img, f'x={x * 100:.0f}cm', (int(t[0]) + 4, int(t[1]) + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
    for y in np.arange(-0.3, 0.31, 0.1):
        p = proj([[0.15, y, zb(0.15, y)], [0.575, y, zb(0.575, y)]]); cv2.line(img, tuple(p[0]), tuple(p[1]), (255, 255, 255), 1, cv2.LINE_AA)
    def lab(t, p, c):
        cv2.putText(img, t, p, cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4, cv2.LINE_AA); cv2.putText(img, t, p, cv2.FONT_HERSHEY_SIMPLEX, 0.6, c, 2, cv2.LINE_AA)
    lab('gruen: senkrecht greifbar', (15, 25), (60, 200, 60)); lab('gelb: mit gekipptem Greifer', (15, 50), (40, 220, 240))
    lab('rot: nicht greifbar', (15, 75), (80, 80, 240)); lab('gleiche Pruefung wie stufe2.py, Wuerfel gerade und 45 Grad verdreht', (15, 100), (255, 255, 255))
    for cu in cubes:
        u, v = proj([[cu['x'], cu['y'], cu['oben_z']]])[0]
        cv2.circle(img, (int(u), int(v)), 20, (255, 255, 255), 2, cv2.LINE_AA)
    cv2.imwrite(OUT, img, [cv2.IMWRITE_JPEG_QUALITY, 88])
    n = np.bincount(res, minlength=3); print('Zellen rot/gelb/gruen', n.tolist(), 'Brett', np.round(plane, 4))
    xs = [x for (x, y), c in zip(cells, res) if c > 0 and abs(y) < 0.01]; print('auf der Mittellinie greifbar bis x =', max(xs) if xs else None)
