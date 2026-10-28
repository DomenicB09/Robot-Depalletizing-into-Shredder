"""Prueft eine Gelenk-Sequenz Schritt fuer Schritt auf Selbstkollision und Bodenabstand."""
import json
import sys
import numpy as np
import sim_lib as S
import collide as C

SELF_MIN_MM = 10.0     # geforderter Mindestabstand zwischen nicht benachbarten Gliedern
FLOOR_MIN_MM = 30.0    # geforderter Abstand zur Montageplatte
# Nullpose ist konstruktiv eng (Oberarm 6,4 mm ueber Sockel): Paar base_link-link2 nur
# beanstanden, wenn enger als in der Nullpose.
ZERO_POSE_PAIRS = {('base_link', 'link2'): 6.0}


def interpolate(a, b, step_deg=1.5):
    a, b = np.array(a, float), np.array(b, float)
    n = max(1, int(np.ceil(np.abs(b - a).max() / step_deg)))
    for k in range(1, n + 1):
        s = 0.5 - 0.5 * np.cos(np.pi * k / n)
        yield list(a + (b - a) * s)


def evaluate(seq, start, m=None, d=None, c=None, step_deg=1.5):
    if m is None:
        m, d = S.load()
        c = C.Checker(m, d)
    cur = list(start)
    results = []
    for name, goal in seq:
        worst_self, worst_pair, worst_floor, floor_body, worst_pose = np.inf, None, np.inf, None, None
        for pose in interpolate(cur, goal, step_deg):
            S.set_pose(m, d, pose)
            ds, pair, fz, fb = c.check()
            if ds < worst_self:
                worst_self, worst_pair, worst_pose = ds, pair, pose
            if fz < worst_floor:
                worst_floor, floor_body = fz, fb
        ds_mm, fz_mm = worst_self * 1000, worst_floor * 1000
        limit = ZERO_POSE_PAIRS.get(worst_pair, SELF_MIN_MM)
        if ds_mm <= 0.5:
            verdict = 'KOLLISION'
        elif ds_mm < limit or fz_mm < FLOOR_MIN_MM:
            verdict = 'KNAPP'
        else:
            verdict = 'OK'
        results.append({'segment': name, 'ziel_grad': [round(g, 1) for g in goal],
                        'min_selbstabstand_mm': round(ds_mm, 1), 'paar': worst_pair,
                        'engste_pose_grad': [round(p, 1) for p in worst_pose],
                        'min_bodenabstand_mm': round(fz_mm, 1), 'boden_glied': floor_body,
                        'ergebnis': verdict})
        cur = list(goal)
    return results


def print_table(results, title):
    print(f'\n== {title} ==')
    for r in results:
        print(f"{r['ergebnis']:<10} {r['segment']:<24} selbst {r['min_selbstabstand_mm']:6.1f} mm "
              f"{str(r['paar']):<26} boden {r['min_bodenabstand_mm']:6.1f} mm")


if __name__ == '__main__':
    sys.path.insert(0, str(S.HERE.parent / 'hardware'))
    import motor_test as mt
    old = [('Gelenk 1 links', [45, 0, 0, 0, 0, 0]), ('Gelenk 1 rechts', [-45, 0, 0, 0, 0, 0]),
           ('Gelenk 1 Mitte', [0] * 6), ('Gelenk 2 heben', [0, 40, 0, 0, 0, 0]),
           ('Gelenk 2 zurueck', [0] * 6), ('Gelenk 3 strecken', [0, 0, -40, 0, 0, 0]),
           ('Gelenk 3 zurueck', [0] * 6), ('Gelenk 4 +', [0, 0, 0, 60, 0, 0]),
           ('Gelenk 4 -', [0, 0, 0, -60, 0, 0]), ('Gelenk 4 Mitte', [0] * 6),
           ('Gelenk 5 +', [0, 0, 0, 0, 45, 0]), ('Gelenk 5 -', [0, 0, 0, 0, -45, 0])]
    m, d = S.load()
    c = C.Checker(m, d)
    r_old = evaluate(old, [0] * 6, m, d, c)
    print_table(r_old, 'Alter Ablauf (gestern am Arm, Abbruch bei Gelenk 5 +)')
    new = ([('Freifahren (J2/J3)', [0, 30, -60, 0, 0, 0]), ('Ausgangspose', mt.SAFE)]
           + mt.INDIVIDUAL + mt.COMBO + [('Greifer (Pose halten)', mt.SAFE)] + mt.HOME)
    r_new = evaluate(new, [0] * 6, m, d, c)
    print_table(r_new, 'Neuer Ablauf (motor_test.py)')
    json.dump({'alt': r_old, 'neu': r_new}, open(S.HERE / 'check_results.json', 'w'), indent=1)
