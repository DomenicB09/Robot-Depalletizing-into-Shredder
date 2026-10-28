import sys
from pathlib import Path
import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parent.parent / 'hardware'))


@pytest.fixture(scope='session')
def world():
    import sim_lib as S
    import collide as C
    m, d = S.load()
    return S, m, d, C.Checker(m, d)
