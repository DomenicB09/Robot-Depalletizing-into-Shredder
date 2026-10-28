"""Offline-Tests des Motortests (motor_test.py) gegen einen simulierten Arm auf CAN-Ebene."""
import pytest
import go_zero as gz
import motor_test as mt
from sim_arm import Clock, FastArm


def run(start=None, mode0=0x01, **kw):
    c = Clock()
    arm = FastArm(c, start or [0] * 6, mode=mode0, needs_reset=False, enabled=(mode0 == 0x01), **kw)
    arm.move = 0x01 if mode0 == 0x01 else 0x00
    rep = {'segments': []}
    mt.run(gz.Robot(arm, clock=c), mt.parse(['--execute']), rep, log=lambda *a: None)
    return rep, arm


def test_complete_run_returns_to_zero():
    rep, arm = run()
    assert rep['completed']
    assert len(rep['segments']) == 25
    assert rep['gripper'] == {'auf': 50.0, 'zu': 0.0}
    assert max(abs(a) for a in arm.angles) <= 1000


def test_start_from_sagged_pose():
    rep, _ = run(start=[-1189, -2357, 1772, -535, 20074, 375], mode0=0x00)
    assert rep['completed']
    assert rep['segments'][0]['name'].startswith('Freifahren')


def test_without_gripper_feedback():
    rep, _ = run(gripper=False)
    assert rep['gripper'] == 'keine Rueckmeldung'


def test_blocked_joint_stops():
    with pytest.raises(gz.StopError, match='Nachlauffehler'):
        run(block_joint=2)


def test_slow_arm_stops():
    with pytest.raises(gz.StopError, match='Nachlauffehler'):
        run(rate=150)


def test_teach_mode_refused():
    c = Clock()
    arm = FastArm(c, [0] * 6, mode=0x02, needs_reset=False)
    with pytest.raises(gz.StopError, match='Teach'):
        mt.run(gz.Robot(arm, clock=c), mt.parse(['--execute']), {'segments': []}, log=lambda *a: None)


def test_wrist_tests_happen_in_raised_pose():
    """Gelenk 5/6 duerfen nie in der Nullpose gekippt werden (Kollision am 27.10.2026)."""
    for name, pose in mt.INDIVIDUAL + mt.COMBO:
        if pose[4] != 0:
            assert pose[1] >= 30 and pose[2] <= -60, name
