"""Offline-Tests der Nullfahrt (go_zero.py) gegen einen simulierten Arm auf CAN-Ebene."""
import pytest
import go_zero as gz
from sim_arm import Clock, SimArm

START = [-3515, 5556, -6123, -1197, 8733, 1103]   # gemessen am 27.10.2026


def run(start, *argv, **arm_kw):
    c = Clock()
    arm = SimArm(c, start, **arm_kw)
    rep = {'trace': []}
    gz.run(gz.Robot(arm, clock=c), gz.parse(['--execute', '--yes', *argv]), rep, log=lambda *a: None)
    return rep


@pytest.mark.parametrize('name,start,kw,reset', [
    ('Teach -> Reset -> Null', START, {}, True),
    ('Bereits CAN', START, dict(mode=0x01, needs_reset=False), False),
    ('Standby ohne Reset', START, dict(mode=0x00, needs_reset=False), False),
    ('Mit Motorgrenzen', START, dict(answer_limits=True), True),
    ('Standby, Motoren aus (nach Absacken)', [-3125, -2321, 781, -433, 24003, 17923],
     dict(mode=0x00, needs_reset=False, enabled=False), False),
    ('Weiterfahrt aus CAN (nach USB-Abbruch)', [0, 0, 0, 0, 18370, 12100],
     dict(mode=0x01, needs_reset=False), False),
])
def test_reaches_zero(name, start, kw, reset):
    rep = run(start, **kw)
    assert rep['completed']
    assert all(abs(a) <= 300 for a in rep['final_millideg'])
    assert bool(rep.get('reset_sent')) == reset


@pytest.mark.parametrize('start,msg', [
    ([-3515, 45000, -6123, -1197, 8733, 1103], 'mehr als'),
    ([-3515, 5556, 6000, -1197, 8733, 1103], 'ausserhalb der Grenzen'),
])
def test_rejects_bad_start(start, msg):
    with pytest.raises(gz.StopError, match=msg):
        run(start)


def test_no_reset_option():
    with pytest.raises(gz.StopError, match='Reset nicht erlaubt'):
        run(START, '--no-reset')
