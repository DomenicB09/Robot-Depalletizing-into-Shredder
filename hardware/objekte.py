"""Meilenstein 4: Objekte ueber das Tiefenbild finden (Hoehe ueber der Brettebene), unabhaengig von der Farbe.
Liefert je Objekt Lage, Drehung, Grundflaeche (Laenge x Breite), Hoehe und eine grobe Form."""
import math
import numpy as np
import cv2
import stufe2_core as sc

MIN_H = 0.008          # alles hoeher als 8 mm ueber dem Brett ist ein Objekt
MIN_PX = 120


def board_plane(B, area):
    x, y, z = B[..., 0], B[..., 1], B[..., 2]
    inside = (x > area[0]) & (x < area[1]) & (y > area[2]) & (y < area[3]) & ~np.isnan(z)
    pts = B[inside][::23]
    pts = pts[(pts[:, 2] > -0.01) & (pts[:, 2] < 0.06)]
    A = np.c_[pts[:, 0], pts[:, 1], np.ones(len(pts))]
    zz = pts[:, 2]
    coef = np.linalg.lstsq(A, zz, rcond=None)[0]
    for tol in (0.01, 0.005, 0.003):
        keep = np.abs(zz - A @ coef) < tol
        coef = np.linalg.lstsq(A[keep], zz[keep], rcond=None)[0]
    return coef, inside


def detect_objects(cal, color_rgb, depth_m, area=(0.12, 0.60, -0.45, 0.45)):
    B = sc.to_base(cal, depth_m)
    plane, inside = board_plane(B, area)
    hmap = B[..., 2] - (plane[0] * B[..., 0] + plane[1] * B[..., 1] + plane[2])
    mask = (inside & (np.nan_to_num(hmap, nan=0) > MIN_H)).astype(np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((11, 11), np.uint8))   # Ring/Hohlteile zusammenhalten
    n, lab, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    # Teile, die fast aneinanderliegen (z. B. die zwei Haelften einer Klebebandrolle), zusammenfassen
    groups = {i: i for i in range(1, n) if stats[i, cv2.CC_STAT_AREA] >= MIN_PX}
    rects, low, pts = {}, {}, {}
    for i in groups:
        P = B[lab == i]
        P = P[~np.isnan(P[:, 2])]
        pts[i] = P[:, :2]
        rects[i] = cv2.minAreaRect((P[:, :2] * 1000).astype(np.float32))
        hh = P[:, 2] - (plane[0] * P[:, 0] + plane[1] * P[:, 1] + plane[2])
        low[i] = np.percentile(hh, 95) < 0.02

    def root(i):
        while groups[i] != i:
            i = groups[i]
        return i
    ids = list(groups)
    for a in range(len(ids)):
        for b in range(a + 1, len(ids)):
            ia, ib = ids[a], ids[b]
            (ca, sa, aa), (cb, sb, ab) = rects[ia], rects[ib]
            grow = 20 if (low[ia] and low[ib]) else 6              # flache Teile (Ring-Haelften): bis 2 cm Luck
            ra = (ca, (sa[0] + grow, sa[1] + grow), aa)
            rb = (cb, (sb[0] + grow, sb[1] + grow), ab)
            if cv2.rotatedRectangleIntersection(ra, rb)[0] == cv2.INTERSECT_NONE:
                continue
            if grow > 6:                                          # nur, wenn das Ganze greifbar schmal bleibt
                both = np.vstack([pts[ia], pts[ib]]) * 1000
                if min(cv2.minAreaRect(both.astype(np.float32))[1]) > 66:
                    continue
            groups[root(ib)] = root(ia)
    merged = {}
    for i in ids:
        merged.setdefault(root(i), []).append(i)
    objs = []
    for members in merged.values():
        m = np.isin(lab, members)
        P = B[m]
        h = hmap[m]
        ok = ~np.isnan(h)
        P, h = P[ok], h[ok]
        hmax = float(np.percentile(h, 95))
        if hmax < MIN_H + 0.002:
            continue
        core = P[h > 0.5 * hmax]                        # unscharfe Raender weg (Tiefenbild verwischt Kanten)
        (cx, cy), (a, b), ang = cv2.minAreaRect((core[:, :2] * 1000).astype(np.float32))
        L, W = max(a, b) / 1000, min(a, b) / 1000
        long_ang = ang if a >= b else ang + 90             # Richtung der langen Seite [Grad]
        hull = cv2.convexHull((core[:, :2] * 1000).astype(np.float32))
        fill = cv2.contourArea(hull) / max(a * b, 1)       # Quadrat/Rechteck ~1, Kreis ~0.785
        # Querschnitt quer zur langen Achse: liegender Zylinder ist in der Mitte hoeher als am Rand
        u = np.array([math.cos(math.radians(long_ang)), math.sin(math.radians(long_ang))])
        rel = core[:, :2] - np.array([cx, cy]) / 1000
        across = np.abs(rel @ np.array([-u[1], u[0]]))
        hc = core[:, 2] - (plane[0] * core[:, 0] + plane[1] * core[:, 1] + plane[2])
        mid = hc[across < 0.25 * W].mean() if np.any(across < 0.25 * W) else hmax
        edge = hc[across > 0.35 * W].mean() if np.any(across > 0.35 * W) else hmax
        profile = edge / max(mid, 1e-3)
        if L > 2.0 * W:
            form = 'lang'
        elif fill < 0.84 and L < 1.25 * W:
            form = 'rund'
        else:
            form = 'kompakt'
        mean_rgb = color_rgb[m].mean(axis=0)
        objs.append({'x': cx / 1000, 'y': cy / 1000, 'laenge': L, 'breite': W, 'hoehe': hmax,
                     'drehung_grad': float(((long_ang + 90) % 180) - 90), 'form': form,
                     'fuellgrad': round(float(fill), 2), 'profil': round(float(profile), 2),
                     'brett_z': float(plane[0] * cx / 1000 + plane[1] * cy / 1000 + plane[2]),
                     'farbe_rgb': [int(v) for v in mean_rgb], 'flaeche_px': int(m.sum()),
                     'pixel': [float(np.mean(np.nonzero(m)[1])), float(np.mean(np.nonzero(m)[0]))]})
    objs.sort(key=lambda o: math.hypot(o['x'], o['y']))
    return objs, plane
