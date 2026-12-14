"""Fernstart: fuehrt freigegebene Ablaeufe aus, sobald im Ordner fernstart/ eine Auftragsdatei
<name>.start auftaucht (z. B. von Claude ueber den verbundenen Ordner angelegt).

Nur diese festen Ablaeufe sind moeglich, keine beliebigen Befehle. Fenster offen lassen;
Schliessen des Fensters beendet den Fernstart. Ausgabe erscheint hier im Fenster und in
fernstart/letzter_lauf.log, Status in fernstart/status.json.
"""
from datetime import datetime
import json
import queue
import threading
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parent
BOX = ROOT / 'fernstart'
PY = [sys.executable, '-u']
JOBS = {
    'bus_diag':  PY + ['bus_diag.py'],
    'ziel1_1':   PY + ['ziel1_hardware.py', '--execute', '--cubes', '1'],
    'ziel1_3':   PY + ['ziel1_hardware.py', '--execute', '--cubes', '3'],
    'ziel1_10':  PY + ['ziel1_hardware.py', '--execute', '--cubes', '10'],
    'rueckweg':  PY + ['ziel1_recover.py'],
    'nullfahrt': PY + ['go_zero.py', '--execute', '--yes'],
    'ziel1':     PY + ['ziel1_hardware.py', '--execute'],
    'pruef':     PY + ['ziel1_hardware.py', '--execute'],
    'kamera':    PY + ['kamera_snapshot.py'],
    'kamera_live': PY + ['kamera_live.py'],
    'kalib_probe': PY + ['kalibrierung_aufnahme.py'],
    'kalibrierung': PY + ['kalibrierung_aufnahme.py', '--execute'],
    'stufe2_vorschau': PY + ['stufe2.py'],
    'stufe2_1':  PY + ['stufe2.py', '--execute', '--cubes', '1'],
    'stufe2_alle': PY + ['stufe2.py', '--execute', '--cubes', '10'],
    'm4_vorschau': PY + ['stufe2.py', '--objekte'],
    'm4_test':   PY + ['stufe2.py', '--execute', '--objekte', '--cubes', '10', '--vel', '16', '--speed', '48', '--grip-time', '0.8', '--effort', '2', '--testreihe'],
    'stufe2_test': PY + ['stufe2.py', '--execute', '--cubes', '10', '--vel', '16', '--speed', '48', '--grip-time', '0.8', '--testreihe'],
    'kamera_setup': PY + ['-m', 'pip', 'install', 'pyrealsense2==2.59.2.11152', 'numpy', 'opencv-python'],
}
# Optionen fuer 'ziel1' und 'pruef' als JSON in der Auftragsdatei, nur diese Schluessel und Bereiche
OPTIONS = {
    'cubes':    ('--cubes', int, 1, 10),
    'cube':     ('--check', int, 0, 9),
    'close_mm': ('--close-mm', float, 0.0, 70.0),
    'effort':   ('--effort', float, 0.2, 3.0),
    'hold':     ('--hold', float, 5.0, 120.0),
    'vel':      ('--vel', float, 2.0, 30.0),
    'speed':    ('--speed', int, 10, 60),
    'grip_time': ('--grip-time', float, 0.5, 2.0),
    'start':    ('--start', int, 0, 9),
    'on_miss':  ('--on-miss', str, None, None),
    'check_grasp': ('--check-grasp', bool, None, None),
}


def build_command(name, text):
    cmd = list(JOBS[name])
    if name not in ('ziel1', 'pruef'):
        return cmd
    opts = json.loads(text) if text.strip() else {}
    if name == 'pruef':
        opts.setdefault('cube', 0)
    elif 'cube' in opts:
        raise ValueError('"cube" nur bei pruef')
    if name == 'pruef' and set(opts) & {'start', 'on_miss', 'check_grasp', 'cubes'}:
        raise ValueError('start/on_miss/check_grasp/cubes nur bei ziel1')
    for key, value in opts.items():
        if key not in OPTIONS:
            raise ValueError(f'Option {key} nicht erlaubt')
        flag, typ, lo, hi = OPTIONS[key]
        if typ is bool:
            if value is True:
                cmd.append(flag)
            continue
        if typ is str:
            if value not in ('weiter', 'stopp'):
                raise ValueError(f'{key}={value} nicht erlaubt')
            cmd += [flag, value]
            continue
        v = typ(value)
        if not lo <= v <= hi:
            raise ValueError(f'{key}={v} ausserhalb {lo}..{hi}')
        cmd += [flag, str(v)]
    return cmd


def write_status(**kw):
    kw['zeit'] = datetime.now().isoformat(timespec='seconds')
    (BOX / 'status.json').write_text(json.dumps(kw, indent=1), encoding='utf-8')


def take_request():
    for f in sorted(BOX.glob('*.start')):
        if f.name == 'stop.start':
            f.unlink(missing_ok=True)
            continue
        name = f.stem
        try:
            text = f.read_text(encoding='utf-8')
            f.unlink()
        except OSError:
            continue
        return name, text
    return None, ''



def run(name, cmd):
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    log_path = BOX / f'{stamp}_{name}.log'
    print(f'\n=== {datetime.now():%H:%M:%S} Auftrag: {name} {" ".join(cmd[3:])} ===', flush=True)
    write_status(auftrag=name, zustand='laeuft', log=log_path.name)
    proc = subprocess.Popen(cmd, cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            stdin=subprocess.DEVNULL)
    stopped = False
    lines = queue.Queue()

    def reader():                          # eigener Thread: Stopp wirkt auch ohne neue Ausgabe
        for line in proc.stdout:
            lines.put(line)
        lines.put(None)

    threading.Thread(target=reader, daemon=True).start()
    last_beat = 0.0
    with open(log_path, 'w', encoding='utf-8') as log:
        while True:
            try:
                line = lines.get(timeout=0.2)
            except queue.Empty:
                line = b''
            if line is None:
                break
            if line:
                text = line.decode('utf-8', errors='replace').rstrip()
                print(text, flush=True)
                log.write(text + '\n')
                log.flush()
            if time.monotonic() - last_beat > 2:
                (BOX / 'lebt.txt').write_text(datetime.now().isoformat(timespec='seconds'), encoding='utf-8')
                last_beat = time.monotonic()
            if (BOX / 'stop.start').exists() and not stopped:
                (BOX / 'stop.start').unlink(missing_ok=True)
                proc.terminate()
                stopped = True
                print('>>> STOP-Auftrag: Ablauf beendet. Arm haelt die letzte Zielposition.', flush=True)
    code = proc.wait()
    (BOX / 'letzter_lauf.log').write_text(log_path.read_text(encoding='utf-8'), encoding='utf-8')
    write_status(auftrag=name, zustand='gestoppt' if stopped else 'fertig', exitcode=code, log=log_path.name)
    print(f'=== Ende {name}: Code {code} ===\n', flush=True)


def main():
    BOX.mkdir(exist_ok=True)
    for f in BOX.glob('*.start'):          # alte Auftraege nicht ausfuehren
        f.unlink(missing_ok=True)
    print(__doc__)
    print('Freigegeben:', ', '.join(JOBS))
    print('Warte auf Auftraege ...', flush=True)
    write_status(zustand='bereit')
    last_beat = 0
    while True:
        if time.monotonic() - last_beat > 2:
            (BOX / 'lebt.txt').write_text(datetime.now().isoformat(timespec='seconds'), encoding='utf-8')
            last_beat = time.monotonic()
        name, text = take_request()
        if name is None:
            time.sleep(0.5)
            continue
        if name == 'neustart':                 # nach einem Update von fernstart.py
            print('Neustart des Fernstarts ...', flush=True)
            import os
            os.execv(sys.executable, [sys.executable, str(Path(__file__).resolve())])
        if name not in JOBS:
            print(f'Unbekannter Auftrag "{name}" ignoriert.', flush=True)
            write_status(zustand='bereit', fehler=f'unbekannter Auftrag {name}')
            continue
        try:
            cmd = build_command(name, text)
        except (ValueError, TypeError) as exc:
            print(f'Auftrag "{name}" abgelehnt: {exc}', flush=True)
            write_status(zustand='bereit', fehler=f'{name}: {exc}')
            continue
        run(name, cmd)
        write_status(zustand='bereit', letzter=name)
        print('Warte auf Auftraege ...', flush=True)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
