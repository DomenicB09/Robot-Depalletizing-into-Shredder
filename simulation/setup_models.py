"""Laedt das PiPER-Modell (MuJoCo Menagerie, MIT-Lizenz) nach simulation/ext/ (einmalig)."""
import subprocess
from pathlib import Path

EXT = Path(__file__).resolve().parent / 'ext'
REPO = 'https://github.com/google-deepmind/mujoco_menagerie.git'


def main():
    target = EXT / 'mujoco_menagerie'
    if (target / 'agilex_piper' / 'scene.xml').exists():
        print('Modell bereits vorhanden:', target / 'agilex_piper')
        return
    EXT.mkdir(exist_ok=True)
    subprocess.run(['git', 'clone', '--depth', '1', '--filter=blob:none', '--sparse', REPO, str(target)], check=True)
    subprocess.run(['git', 'sparse-checkout', 'set', 'agilex_piper'], cwd=target, check=True)
    print('Fertig:', target / 'agilex_piper')


if __name__ == '__main__':
    main()
