"""Offline-Tests des Ziel-1-Players (ziel1_hardware.py) gegen den simulierten Arm."""
import json
import math

import pytest
import go_zero as gz
import ziel1_hardware as zh
from sim_arm import Clock, FastArm


def run(cubes=1, start=None, mode0=0x00, extra=(), **kw):
    c = Clock()
    arm = FastArm(c, start or [3722, -2329, 1828, 2691, 21006, 1023], mode=mode0,
                  needs_reset=False, enabled=(mode0 == 0x01), **kw)
    rep = {'segments': [], 'gripper': []}
    args = zh.parse(['--execute', '--cubes', str(cubes), '--vel', '30', *extra])
    zh.run(gz.Robot(arm, clock=c), args, rep, log=lambda *a: None)
    return rep, arm


def test_all_points_within_sdk_limits():
    _, plan = zh.load_plan(zh.TRAJ, 10)
    for kind, name, data in plan:
        if kind == 'bahn':
            zh.to_millideg(data)


def test_plan_order_one_cube():
    _, plan = zh.load_plan(zh.TRAJ, 1)
    names = [n for _, n, _ in plan]
    assert names == ['cube_00: anfahren', 'cube_00: oeffnen', 'cube_00: absenken', 'cube_00: greifen',
                     'cube_00: anheben', 'cube_00: zum Eimer', 'cube_00: loslassen', 'zurueck zur Ausgangspose']


def test_detour_opens_gripper_only_once():
    _, plan = zh.load_plan(zh.TRAJ, 4)
    assert [n for _, n, _ in plan].count('cube_03: oeffnen') == 1


def test_segments_chain_without_jumps():
    _, plan = zh.load_plan(zh.TRAJ, 10)
    pts = [zh.to_millideg(d) for k, _, d in plan if k == 'bahn']
    for a, b in zip(pts, pts[1:]):
        assert max(abs(x - y) for x, y in zip(a[-1], b[0])) <= 500


def test_one_cube_from_sagged_standby_pose():
    rep, arm = run(1)
    assert rep['completed']
    assert [g['soll_mm'] for g in rep['gripper']] == [0, 60, 36, 60]
    assert rep['gripper'][2]['ist_mm'] == 36.0
    assert max(abs(a) for a in arm.angles) <= 1000          # wieder auf Null


def test_stay_ends_in_home():
    rep, arm = run(1, extra=['--stay'])
    assert max(abs(a - h * 1000) for a, h in zip(arm.angles, zh.HOME)) <= 1000


def test_blocked_joint_stops():
    with pytest.raises(gz.StopError, match='Nachlauffehler'):
        run(1, block_joint=4)


def test_refuses_failed_simulation(tmp_path):
    rep = json.loads(zh.TRAJ.read_text())
    rep['passed'] = False
    p = tmp_path / 't.json'
    p.write_text(json.dumps(rep))
    with pytest.raises(gz.StopError, match='nicht bestanden'):
        zh.load_plan(p, 1)


def test_recover_from_aborted_approach():
    import ziel1_recover as zr
    c = Clock()
    _, plan = zh.load_plan(zh.TRAJ, 1)
    pts = zh.to_millideg(plan[0][2])
    stuck = [v + 500 for v in pts[len(pts) * 2 // 3]]      # mitten im Anfahren abgebrochen
    arm = FastArm(c, stuck, mode=0x01, needs_reset=False, enabled=True)
    arm.move = 0x01
    rep = {'segments': []}
    zr.run(gz.Robot(arm, clock=c), zr.parse([]), rep, log=lambda *a: None)
    assert rep['completed']
    assert max(abs(a) for a in arm.angles) <= 1000
    back = rep['segments'][0]
    assert back['name'].endswith('rueckwaerts')


def test_wrist_rotation_stays_in_real_range():
    """02.11.2026: J6 blockiert real bei ca. -97 Grad. Alle Bahnen muessen |J6| <= 90 Grad halten."""
    rep = json.loads(zh.TRAJ.read_text())
    j6 = [abs(p[5]) for s in rep['segments'] for p in s['points_rad']]
    assert max(j6) <= math.radians(60)
