"""Plausibilitaet der Ziel-1-Szene (reines Python, kein ROS noetig)."""
import itertools
import math
from pathlib import Path

import pytest

from piper_depal import scene as sc

CFG = Path(__file__).resolve().parent.parent / 'config' / 'ziel1_scene.yaml'


@pytest.fixture(scope='module')
def world():
    return sc.build(sc.load_config(CFG))


def overlap(a, b, gap=0.0):
    return all(abs(a.center[i] - b.center[i]) < (a.size[i] + b.size[i]) / 2 + gap for i in range(3))


def test_ten_cubes_on_pallet(world):
    pallet = next(b for b in world.obstacles if b.name == 'pallet')
    assert len(world.cubes) == 10
    for c in world.cubes:
        for i in (0, 1):
            assert abs(c.center[i] - pallet.center[i]) + c.size[i] / 2 <= pallet.size[i] / 2 + 1e-9, c.name
        assert math.isclose(c.center[2] - c.size[2] / 2, pallet.size[2])


def test_cubes_leave_room_for_open_fingers(world):
    g = world.cfg['gripper']
    for a, b in itertools.combinations(world.cubes, 2):
        assert not overlap(a, b), (a.name, b.name)
    # Backen oeffnen radial (x): Abstand der Reihen muss Oeffnung + Wuerfel + Spiel erlauben
    rows = sorted(world.cfg['cubes']['rows_x'])
    assert rows[1] - rows[0] >= g['open'] + world.cfg['cubes']['size'] / 2 + 0.015


def test_gripper_fits_cube(world):
    g = world.cfg['gripper']
    s = world.cfg['cubes']['size']
    assert 2 * g['open'] > s + 0.01, 'Greifer muss weiter oeffnen als der Wuerfel breit ist'
    assert 2 * 0.035 >= 2 * g['open'], 'PiPER-Greifer oeffnet max. 70 mm'


def test_bin_does_not_touch_pallet(world):
    pallet = next(b for b in world.obstacles if b.name == 'pallet')
    for b in sc.planning_obstacles(world):
        if b.name.startswith('bin_'):
            assert not overlap(b, pallet, gap=0.02), b.name


def test_cubes_within_top_down_reach(world):
    """Arbeitsraumanalyse (MuJoCo): senkrecht greifen nur bis ca. 0,33 m Abstand zur Armachse."""
    for c in world.cubes:
        assert math.hypot(c.center[0], c.center[1]) <= 0.335, c.name


def test_waypoints_point_gripper_down(world):
    wp = sc.plan_cube(world, world.cubes[0])
    for key in ('pre', 'grasp', 'lift'):
        (x, y, z), q = wp[key]
        ax = sc.gripper_axes(math.atan2(y, x), 90)[2]
        assert ax == pytest.approx((0, 0, -1), abs=1e-9)
    assert wp['pre'][0][2] > wp['grasp'][0][2]
    assert len(wp['drops']) == len(wp['drop_pitches'])


def test_quaternion_is_unit():
    for psi in (-2.0, -0.5, 0.0, 0.7, 2.5):
        for pitch in sc.DROP_PITCHES:
            q = sc.gripper_quat(psi, pitch)
            assert math.isclose(sum(v * v for v in q), 1.0, rel_tol=1e-9)


def _edge_error_deg(axis, cube_yaw):
    """Winkel zwischen Backenachse und naechster Wuerfelkanten-Normalen (0 = parallel greifen)."""
    a = math.atan2(axis[1], axis[0]) - cube_yaw
    return abs((math.degrees(a) + 45) % 90 - 45)


@pytest.mark.parametrize('yaw_deg', [0, 17, 30, 45, -60])
def test_fingers_close_square_to_cube_faces(yaw_deg):
    """Fehler vom 28.10.: Greifer war radial ausgerichtet und haette die Wuerfel schraeg gegriffen."""
    cfg = sc.load_config(CFG)
    cfg['cubes']['yaw_deg'] = yaw_deg
    w = sc.build(cfg)
    for c in w.cubes:
        wp = sc.plan_cube(w, c)
        axis = sc.finger_axis_world(wp['finger_angle'], 90)
        assert abs(axis[2]) < 1e-9, 'Backenachse muss waagerecht liegen'
        assert _edge_error_deg(axis, c.yaw) < 1e-6, c.name
        # kleinste Drehung: hoechstens 45 Grad von der radialen Richtung entfernt
        radial = math.atan2(c.center[1], c.center[0])
        d = abs((wp['finger_angle'] - radial + math.pi / 2) % math.pi - math.pi / 2)
        assert d <= math.pi / 4 + 1e-9
