"""Einmessen Kamera <-> Roboter, Teil 2: Auswertung der Aufnahme (laeuft offline, braucht scipy + opencv).

Unbekannt: Lage der Kamera im Roboter-KS (T_base_cam) und Lage des Greifermarkers am Flansch (T_flansch_marker).
Je Pose gilt: T_base_flansch(q) * T_flansch_marker = T_base_cam * T_cam_marker.
Start: Hand-Auge-Loesung von OpenCV (Park), danach Ausgleich ueber die Rueckprojektion aller Markerecken
(Huber-Verlust). Referenzmarker 10-13 werden danach im Roboter-KS abgelegt (fuer die spaetere Nachfuehrung).

  python kalibrierung_auswerten.py <aufnahme-ordner>/daten.json [--marker-config ...] [--out ...]
"""
import argparse, json, math, sys
from pathlib import Path
import numpy as np
import cv2
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parent))
import piper_kin as pk


def T_from(rvec, t):
    T = np.eye(4); T[:3, :3] = Rotation.from_rotvec(rvec).as_matrix(); T[:3, 3] = t; return T


def vec_from(T):
    return np.concatenate([Rotation.from_matrix(T[:3, :3]).as_rotvec(), T[:3, 3]])


def inv(T):
    Ti = np.eye(4); Ti[:3, :3] = T[:3, :3].T; Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]; return Ti


def kabsch(A, B):
    """T mit B ~ R A + t (Punkte als Zeilen)."""
    ca, cb = A.mean(0), B.mean(0)
    U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
    D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
    T = np.eye(4); T[:3, :3] = Vt.T @ D @ U.T; T[:3, 3] = cb - T[:3, :3] @ ca
    return T


def obj_pts(s):
    h = s / 2
    return np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], float)


def K_of(intr):
    return np.array([[intr['fx'], 0, intr['ppx']], [0, intr['fy'], intr['ppy']], [0, 0, 1.0]]), np.array(intr['coeffs'], float)


def median_corners(shots, tid):
    cs = [np.array(s['tags'][str(tid)]['ecken']) for s in shots if str(tid) in s['tags']]
    return (np.median(np.stack(cs), axis=0), len(cs)) if cs else (None, 0)


def pnp(corners, size, K, dist):
    ok, rv, tv = cv2.solvePnP(obj_pts(size), corners.astype(np.float64), K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    return T_from(rv.ravel(), tv.ravel()) if ok else None


def project(K, dist, T_cam_obj, P):
    rv = Rotation.from_matrix(T_cam_obj[:3, :3]).as_rotvec()
    img, _ = cv2.projectPoints(P, rv, T_cam_obj[:3, 3], K, dist)
    return img.reshape(-1, 2)


REF_Z = -0.0175     # Oberkante Grundplatte (OSB) im Roboter-KS: Roboterplatte 18 mm + Papier


def observations(data, markers, K, dist):
    grip_ids = [int(k) for k in markers['greifer']]
    obs = []
    for p in data.get('posen', []):
        shots = [s for s in p['shots'] if s.get('gelenke_mgrad')]
        for gid in grip_ids:
            c, n = median_corners(shots, gid)
            if c is not None and n >= max(3, len(shots) // 2):
                q = np.radians(np.median([s['gelenke_mgrad'] for s in shots], axis=0) / 1000.0)
                size = markers['greifer'][str(gid)]
                obs.append(dict(name=p['name'], q=q, c=c, size=size, gid=gid, T_bf=pk.fk(q), T_ct=pnp(c, size, K, dist)))
    if len(obs) < 5:
        raise SystemExit(f'Nur {len(obs)} Posen mit Greifermarker, mindestens 5 noetig.')
    if len({o['gid'] for o in obs}) > 1:
        raise SystemExit('Mehrere Greifermarker gesehen: nur einen am Greifer lassen.')
    shots = list(data.get('start', {}).get('shots', [])) + [s for p in data.get('posen', []) for s in p['shots']]
    refs = {}
    for tid, size in markers['referenz'].items():
        c, n = median_corners(shots, int(tid))
        if c is not None:
            refs[tid] = dict(T_cr=pnp(c, size, K, dist), size=size, n=n)
    return obs, refs


def initial(obs):
    """Startwert ohne Orientierungen: abwechselnd Kabsch (T_bc) und lineare kleinste Quadrate (Markerort)."""
    P_cam = np.array([o['T_ct'][:3, 3] for o in obs])
    t_ft = np.array([-0.035, 0.0, 0.0])
    for _ in range(50):
        P_b = np.array([o['T_bf'][:3, :3] @ t_ft + o['T_bf'][:3, 3] for o in obs])
        T_bc0 = kabsch(P_cam, P_b)
        A = np.concatenate([o['T_bf'][:3, :3] for o in obs])
        b = np.concatenate([(T_bc0[:3, :3] @ pc + T_bc0[:3, 3]) - o['T_bf'][:3, 3] for o, pc in zip(obs, P_cam)])
        t_ft = np.linalg.lstsq(A, b, rcond=None)[0]
    Xs = [inv(o['T_bf']) @ T_bc0 @ o['T_ct'] for o in obs]
    T_ft0 = np.eye(4)
    T_ft0[:3, :3] = Rotation.from_matrix(np.stack([X[:3, :3] for X in Xs])).mean().as_matrix()
    T_ft0[:3, 3] = t_ft
    return T_bc0, T_ft0


PLANE_PTS = None     # optional: Punkte der Grundplatte im Kamera-KS (aus dem Tiefenbild), liegen auf z = REF_Z
PLANE_SIGMA_MM = 3.0


def fit(obs, refs, K, dist, free_off=(), ref_sigma_mm=2.0, x0=None):
    """Ausgleich: Rueckprojektion der Greifermarker-Ecken [px] + Referenzmarker liegen auf der
    Grundplatte (z = REF_Z, Unsicherheit ref_sigma_mm) + optional Nullpunktfehler einzelner Gelenke."""
    if x0 is None:
        T_bc0, T_ft0 = initial(obs)
        x0 = np.concatenate([vec_from(T_bc0), vec_from(T_ft0), np.zeros(len(free_off))])

    def unpack(x):
        off = np.zeros(6)
        for k, i in enumerate(free_off):
            off[i] = x[12 + k]
        return T_from(x[:3], x[3:6]), T_from(x[6:9], x[9:12]), off

    def resid(x):
        T_bc, T_ft, off = unpack(x)
        Tcb = inv(T_bc)
        r = [(project(K, dist, Tcb @ pk.fk(o['q'] + off) @ T_ft, obj_pts(o['size'])) - o['c']).ravel() for o in obs]
        if ref_sigma_mm:
            for ref in refs.values():
                P = (T_bc @ ref['T_cr'] @ np.c_[obj_pts(ref['size']), np.ones(4)].T)[2]
                r.append((P - REF_Z) * 1000.0 / ref_sigma_mm)
        if PLANE_PTS is not None:
            r.append(((PLANE_PTS @ T_bc[:3, :3].T + T_bc[:3, 3])[:, 2] - REF_Z) * 1000.0 / PLANE_SIGMA_MM / math.sqrt(len(PLANE_PTS) / 20))
        return np.concatenate(r)

    sol = least_squares(resid, x0, loss='huber', f_scale=1.0)
    T_bc, T_ft, off = unpack(sol.x)
    n = len(obs) * 8
    res = sol.fun[:n].reshape(-1, 4, 2)
    plane_mm = None
    if PLANE_PTS is not None:
        zb = (PLANE_PTS @ T_bc[:3, :3].T + T_bc[:3, 3])[:, 2]
        plane_mm = [round(float(np.median(zb - REF_Z)) * 1000, 2), round(float(np.std(zb)) * 1000, 2)]
    return dict(plane_mm=plane_mm, x=sol.x, T_bc=T_bc, T_ft=T_ft, off=off, rms_px=float(np.sqrt((res ** 2).sum(-1).mean())),
                per_pose_px=np.sqrt((res ** 2).sum(-1).mean(-1)),
                ref_res_mm=sol.fun[n:n + 4 * len(refs)] * ref_sigma_mm if ref_sigma_mm else None)


def loo_mm(obs, refs, K, dist, free_off):
    """Kreuzvalidierung: je Pose ohne diese Pose ausgleichen, dann deren Markermitte vorhersagen [mm]."""
    errs = []
    for i in range(len(obs)):
        rest = obs[:i] + obs[i + 1:]
        f = fit(rest, refs, K, dist, free_off)
        o = obs[i]
        pred = (pk.fk(o['q'] + f['off']) @ f['T_ft'])[:3, 3]
        meas = (f['T_bc'] @ o['T_ct'])[:3, 3]
        d = pred - meas
        errs.append(np.linalg.norm(d[:2]))       # quer zur Blickrichtung: was fuers Greifen zaehlt
    return np.array(errs) * 1000


def solve(data, markers, free_off=()):
    K, dist = K_of(data['kamera']['intrinsik'])
    obs, refs = observations(data, markers, K, dist)
    f = fit(obs, refs, K, dist, free_off)
    f.update(obs=obs, refs=refs, K=K, dist=dist)
    return f


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('daten', nargs='+', help='eine oder mehrere daten.json (gleicher Greifermarker)')
    ap.add_argument('--marker-config', default=None); ap.add_argument('--out', default=None)
    ap.add_argument('--grundplatte', default=None, help='npy: Punkte der Grundplatte im Kamera-KS [m] (aus Tiefenbild)')
    a = ap.parse_args(argv)
    global PLANE_PTS
    if a.grundplatte:
        PLANE_PTS = np.load(a.grundplatte)
    path = Path(a.daten[-1])
    data = json.loads(path.read_text(encoding='utf-8'))
    for extra in a.daten[:-1]:
        d0 = json.loads(Path(extra).read_text(encoding='utf-8'))
        data['posen'] = [dict(p, name=Path(extra).parent.name + ' ' + p['name']) for p in d0.get('posen', [])] + data.get('posen', [])
        data.setdefault('start', {'shots': []})['shots'] += d0.get('start', {}).get('shots', [])
    mc = Path(a.marker_config) if a.marker_config else path.parent.parent / 'marker_config.json'
    markers = json.loads(mc.read_text(encoding='utf-8'))
    K, dist = K_of(data['kamera']['intrinsik'])
    obs, refs = observations(data, markers, K, dist)
    models = {'nur Kamera + Marker': (), 'plus Nullpunkt J2/J3': (1, 2)}
    cv = {name: loo_mm(obs, refs, K, dist, fo) for name, fo in models.items()}
    for name, e in cv.items():
        print(f'Kreuzvalidierung {name:<22}: median {np.median(e):5.1f} mm, max {np.max(e):5.1f} mm')
    best = min(cv, key=lambda n: np.median(cv[n]))
    r = fit(obs, refs, K, dist, models[best])
    T_bc, T_ft = r['T_bc'], r['T_ft']
    out_refs = {tid: {'T_base_marker': (T_bc @ ref['T_cr']).round(6).tolist(), 'T_cam_marker': ref['T_cr'].round(6).tolist(),
                      'bilder': ref['n']} for tid, ref in refs.items()}
    view = T_bc[:3, 2]
    out = {
        'quelle': [str(p) for p in a.daten], 'modell': best, 'posen_genutzt': len(obs),
        'gelenk_nullpunkt_korrektur_grad': np.degrees(r['off']).round(3).tolist(),
        'greifermarker': {'id': obs[0]['gid'], 'groesse_m': obs[0]['size'], 'T_flansch_marker': T_ft.round(6).tolist()},
        'T_base_cam': T_bc.round(6).tolist(),
        'kamera_position_m': T_bc[:3, 3].round(4).tolist(),
        'kamera_blick_neigung_grad': round(math.degrees(math.acos(max(-1, min(1, -view[2])))), 2),
        'intrinsik': data['kamera']['intrinsik'],
        'guete': {'rms_px': round(r['rms_px'], 3),
                  'pose_px': {o['name']: round(float(v), 2) for o, v in zip(obs, r['per_pose_px'])},
                  'kreuzvalidierung_mm': {n: {'median': round(float(np.median(e)), 2), 'max': round(float(np.max(e)), 2)}
                                          for n, e in cv.items()},
                  'grundplatte_hoehe_mm_median_std': r['plane_mm'],
                  'referenzmarker_hoehe_mm': None if r['ref_res_mm'] is None else
                  np.round(np.asarray(r['ref_res_mm']).reshape(-1, 4).mean(1), 2).tolist()},
        'referenzmarker': out_refs,
    }
    target = Path(a.out) if a.out else path.parent.parent / 'kamera_kalibrierung.json'
    target.write_text(json.dumps(out, indent=1), encoding='utf-8')
    print(json.dumps({k: out[k] for k in ('modell', 'posen_genutzt', 'gelenk_nullpunkt_korrektur_grad', 'kamera_position_m',
                                          'kamera_blick_neigung_grad')}, indent=1))
    print('rms px', out['guete']['rms_px'])
    print('geschrieben:', target)


if __name__ == '__main__':
    main()
