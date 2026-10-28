"""Alle Tests des Projekts ausfuehren.

  python run_tests.py          # Offline-Tests (Hardware-Logik, Szene, Kollisionsmodell)
  python run_tests.py --ros    # zusaetzlich Ziel 1 komplett in der MoveIt-Simulation (Linux + ROS 2)

Kein Test bewegt den echten Roboter.
"""
import argparse
import importlib.util
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent


def pytest(name, path, extra_path=None):
    env = dict(os.environ)
    if extra_path:
        env['PYTHONPATH'] = os.pathsep.join([str(extra_path), env.get('PYTHONPATH', '')])
    print(f'\n=== {name} ===', flush=True)
    return subprocess.call([sys.executable, '-m', 'pytest', '-q', str(path)], cwd=path.parent, env=env)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--ros', action='store_true', help='Ziel-1-Simulation mit ROS 2/MoveIt ausfuehren')
    ap.add_argument('--skip-sim', action='store_true', help='MuJoCo-Kollisionstests auslassen (dauern ca. 1 min)')
    a = ap.parse_args()
    results = {}
    results['Hardware-Logik (Nullfahrt, Motortest)'] = pytest(
        'Hardware-Logik gegen simulierten Arm (CAN-Ebene)', ROOT / 'hardware' / 'tests')
    results['Ziel-1-Szene'] = pytest(
        'Ziel-1-Szene (Geometrie, Reichweite)', ROOT / 'ros2_ws' / 'src' / 'piper_depal' / 'test',
        ROOT / 'ros2_ws' / 'src' / 'piper_depal')
    if a.skip_sim:
        results['Kollisionsmodell (MuJoCo)'] = 'uebersprungen'
    elif importlib.util.find_spec('mujoco') is None or importlib.util.find_spec('fcl') is None:
        print('\n=== Kollisionsmodell: uebersprungen (pip install -r requirements-sim.txt) ===')
        results['Kollisionsmodell (MuJoCo)'] = 'uebersprungen'
    else:
        if not (ROOT / 'simulation' / 'ext' / 'mujoco_menagerie' / 'agilex_piper' / 'scene.xml').exists():
            subprocess.check_call([sys.executable, 'setup_models.py'], cwd=ROOT / 'simulation')
        results['Kollisionsmodell (MuJoCo)'] = pytest(
            'Kollisionsmodell (Nachstellung 27.10., Motortest-Ablauf)', ROOT / 'simulation' / 'tests')
    if a.ros:
        print('\n=== Ziel 1 in der MoveIt-Simulation ===', flush=True)
        results['Ziel 1 (MoveIt + Nachpruefung)'] = subprocess.call(['bash', str(ROOT / 'tools' / 'run_ziel1_sim.sh')])
    print('\n' + '=' * 60)
    failed = False
    for name, code in results.items():
        state = code if isinstance(code, str) else ('BESTANDEN' if code == 0 else 'FEHLGESCHLAGEN')
        failed |= state == 'FEHLGESCHLAGEN'
        print(f'{state:<15} {name}')
    return 1 if failed else 0


if __name__ == '__main__':
    raise SystemExit(main())
