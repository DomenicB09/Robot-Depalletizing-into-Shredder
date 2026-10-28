"""Kollisionsmodell gegen reale Beobachtungen pruefen und Motortest-Ablauf absichern."""
import check_sequence as CS


def clearance(world, pose):
    S, m, d, c = world
    S.set_pose(m, d, pose)
    dist, pair, floor, _ = c.check()
    return dist * 1000, pair, floor * 1000


def test_zero_pose_is_collision_free(world):
    dist, pair, floor = clearance(world, [0] * 6)
    assert dist > 5 and floor > 50, (dist, pair)


def test_reproduces_wrist_collision_from_27_10(world):
    """Real: Gelenk 5 blieb in Nullpose bei 20,07 Grad am Schultergehaeuse haengen."""
    d18, _, _ = clearance(world, [0, 0, 0, 0, 18, 0])
    d24, pair, _ = clearance(world, [0, 0, 0, 0, 24, 0])
    assert 0 < d18 < 10
    assert d24 <= 0.5 and pair == ('link1', 'link5')


def test_old_sequence_flags_joint5(world):
    S, m, d, c = world
    old = [('Gelenk 4 +', [0, 0, 0, 60, 0, 0]), ('Gelenk 4 Mitte', [0] * 6),
           ('Gelenk 5 +', [0, 0, 0, 0, 45, 0])]
    res = CS.evaluate(old, [0] * 6, m, d, c)
    assert res[-1]['ergebnis'] == 'KOLLISION'


def test_motor_test_sequence_is_collision_free(world):
    import motor_test as mt
    S, m, d, c = world
    seq = ([('Freifahren', mt.SAFE)] + mt.INDIVIDUAL + mt.COMBO + mt.HOME)
    res = CS.evaluate(seq, [0] * 6, m, d, c, step_deg=4.0)
    bad = [r for r in res if r['ergebnis'] == 'KOLLISION' or r['min_bodenabstand_mm'] < 30]
    assert not bad, bad
