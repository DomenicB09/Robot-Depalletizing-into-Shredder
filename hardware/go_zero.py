"""PiPER Nullfahrt (Laborversion, gelockerte Pruefungen).

Ablauf:
  1. Status und Winkel lesen (Motorgrenzen werden abgefragt, sind aber optional).
  2. Pruefen: kein Fehler, alle Winkel in SDK-Grenzen und hoechstens --max-start Grad (Standard 30) von Null.
  3. Falls noetig: Wechsel in CAN-Steuerung / MOVE_J.
     - Erst direkter Wechsel per 0x151.
     - Reagiert der Arm nicht (nach Teach-Modus ueblich), einmal Reset 0x150 laut
       AgileX-SDK ("nach Teach-Modus einmal ausfuehren"). ACHTUNG: Beim Reset werden
       die Motoren kurz stromlos, der Arm kann ein Stueck absacken. Danach Motoren
       freigeben (0x471) und erneut in CAN/MOVE_J wechseln.
  4. Gelenkziele per Rampe auf 0 fuehren (Standard 1 Grad/s, Geschwindigkeit 10 %).
  5. Ende: Arm haelt Null in CAN/MOVE_J, Motoren bleiben aktiv.

Strg+C stoppt das Senden neuer Ziele, ist aber KEIN Not-Halt.
Ohne --execute: Offline-Vorschau ohne Hardwarezugriff.
"""
import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import struct
import time

ROOT = Path(__file__).resolve().parent
# SDK-Gelenkgrenzen in 0.001 Grad
SDK_LIMITS = [(-149994, 149994), (0, 179908), (-169996, 0),
              (-99981, 99981), (-69900, 69900), (-119999, 119999)]
LIMIT_TOLERANCE = 3000          # 3 Grad Messtoleranz an Bereichsgrenzen (Null liegt bei J2/J3 auf der Grenze)
FEEDBACK = [0x2A1, 0x2A5, 0x2A6, 0x2A7, *range(0x261, 0x267)]
SLOW_MAX_AGE = 1.0              # Motor-Statusframes 0x261-0x266 [s]
CTRL_MODES = {0x00: 'Standby', 0x01: 'CAN', 0x02: 'Teach', 0x03: 'Ethernet', 0x04: 'WiFi',
              0x05: 'Fernbedienung', 0x06: 'Linkage-Teach', 0x07: 'Offline-Trajektorie'}


class StopError(RuntimeError):
    pass


def angles_of(latest):
    return [v for key in (0x2A5, 0x2A6, 0x2A7) for v in struct.unpack('>ii', latest[key])]


def motors_enabled(latest):
    return all(latest[k][5] & 0x40 for k in range(0x261, 0x267))


def motor_faults(latest):
    return [k - 0x260 for k in range(0x261, 0x267) if latest[k][5] & 0xBF]


def joint_frames(target):
    if len(target) != 6 or any(type(v) is not int for v in target):
        raise StopError('Sechs ganzzahlige Zielwinkel erforderlich.')
    for n, v in enumerate(target):
        lo, hi = SDK_LIMITS[n]
        if not lo <= v <= hi:
            raise StopError(f'Ziel Gelenk {n + 1} ausserhalb SDK-Grenzen: {v / 1000:.3f} Grad')
    return [(0x155 + i, struct.pack('>ii', *target[2 * i:2 * i + 2])) for i in range(3)]


def clamp_sdk(angles):
    """Haltewinkel knapp ausserhalb (z. B. J2 = -2 Grad nach Absacken) auf die Grenze setzen."""
    return [max(lo, min(hi, a)) for a, (lo, hi) in zip(angles, SDK_LIMITS)]


def ramp(target, step):
    return [v - max(-step, min(step, v)) for v in target]


class Robot:
    """Duenne Schicht ueber dem CAN-Adapter; im Test durch eine Simulation ersetzbar."""

    def __init__(self, bus, clock=time.monotonic):
        self.bus = bus
        self.clock = clock
        self.latest, self.stamps, self.limits = {}, {}, {}
        self.sent = []
        self.latch_faults = False
        self.foreign_check = False

    def read_for(self, seconds):
        deadline = self.clock() + seconds
        while self.clock() < deadline:
            frame = self.bus.recv(timeout_ms=10)
            if frame is None:
                continue
            can_id, data = frame
            self.latest[can_id] = data
            self.stamps[can_id] = self.clock()
            if can_id == 0x473 and 1 <= data[0] <= 6:
                hi, lo, spd = struct.unpack('>hhH', data[1:7])
                self.limits[data[0]] = (lo * 100, hi * 100)
            if self.latch_faults:
                if can_id == 0x2A1 and (data[1] != 0 or data[3] != 0 or data[6:8] != b'\0\0'):
                    raise StopError(f'Fehler-/Teach-Status waehrend der Fahrt: {data.hex(" ")}')
                if 0x261 <= can_id <= 0x266 and data[5] & 0xBF:
                    raise StopError(f'Motorfehler Gelenk {can_id - 0x260}: {data.hex(" ")}')
            if self.foreign_check and can_id in (0x150, 0x151, 0x155, 0x156, 0x157, 0x471):
                raise StopError('Steuerbefehle eines anderen CAN-Teilnehmers erkannt.')

    def send(self, can_id, data):
        data = bytes(data)
        self.bus.send(can_id, data)
        self.sent.append({'t': round(self.clock(), 3), 'id': f'0x{can_id:03X}', 'data': data.hex(' ')})

    def fresh(self, max_age=0.3, slow_max_age=SLOW_MAX_AGE):
        """Status und Winkel (ca. 200 Hz) muessen juenger als max_age sein. Die Motor-Statusframes
        0x261-0x266 kommen nur mit ca. 30 Hz und gehen bei ausgelastetem Rechner (z. B. Akku-
        Sparmodus) als Erste verloren: dafuer gilt slow_max_age (02.11.2026: 2 Abbrueche wegen 0x265)."""
        now = self.clock()
        missing = [f'0x{k:03X}' for k in FEEDBACK
                   if now - self.stamps.get(k, -math.inf) > (slow_max_age if 0x261 <= k <= 0x266 else max_age)]
        if missing:
            raise StopError('Fehlende/veraltete Rueckmeldungen: ' + ', '.join(missing))

    @property
    def mode(self):
        return self.latest[0x2A1][0]

    def angles(self):
        self.fresh()
        return angles_of(self.latest)

    def send_target(self, target):
        for can_id, payload in joint_frames(target):
            self.send(can_id, payload)

    def set_can_movej(self, speed):
        self.send(0x151, [0x01, 0x01, speed, 0x00, 0x00, 0x00, 0x00, 0x00])

    def enable_all(self):
        self.send(0x471, [7, 0x02, 0, 0, 0, 0, 0, 0])


def check_pose(angles, limits, max_start):
    for n, a in enumerate(angles, 1):
        lo, hi = limits.get(n, SDK_LIMITS[n - 1])
        lo, hi = max(lo, SDK_LIMITS[n - 1][0]), min(hi, SDK_LIMITS[n - 1][1])
        if not lo - LIMIT_TOLERANCE <= a <= hi + LIMIT_TOLERANCE:
            raise StopError(f'Gelenk {n}: {a / 1000:.3f} Grad ausserhalb der Grenzen.')
        if abs(a) > max_start * 1000:
            raise StopError(f'Gelenk {n}: {a / 1000:.3f} Grad, mehr als {max_start} Grad von Null.')


def run(robot, args, report, log=print, countdown=True):
    r = robot
    r.read_for(1.0)
    r.fresh()
    for n in range(1, 7):                       # nur Abfrage, optional
        r.send(0x472, [n, 1, 0, 0, 0, 0, 0, 0])
        r.read_for(0.3)
    r.fresh()
    status = r.latest[0x2A1]
    report['status_before'] = status.hex(' ')
    report['robot_limits'] = {n: v for n, v in r.limits.items()}
    log(f'Modus: {CTRL_MODES.get(status[0], hex(status[0]))}, Armstatus {status[1]}, '
        f'Teach-Status {status[3]}, Fehlercode {status[6:8].hex()}')
    log('Motorgrenzen vom Arm: ' + ('erhalten' if len(r.limits) == 6 else
                                     f'{len(r.limits)}/6 beantwortet -> SDK-Grenzen werden verwendet'))
    if status[1] != 0 or status[6:8] != b'\0\0':
        raise StopError(f'Arm meldet Fehler ({status.hex(" ")}). Keine Fahrt.')
    faults = motor_faults(r.latest)
    if faults:
        raise StopError(f'Motorfehler an Gelenk {faults}. Keine Fahrt.')
    start = r.angles()
    report['start_millideg'] = start
    log('Startwinkel [Grad]: ' + ', '.join(f'{a / 1000:.2f}' for a in start))
    check_pose(start, r.limits, args.max_start)

    # Stillstand pruefen
    r.read_for(1.0)
    if max(abs(a - b) for a, b in zip(r.angles(), start)) > 300:
        raise StopError('Arm bewegt sich noch (>0.3 Grad). Keine Fahrt.')

    if countdown:
        log('Start in 5 Sekunden. Bereich frei halten; Netzschalter in Reichweite.')
        for s in range(5, 0, -1):
            log(f'  {s}')
            r.read_for(1.0)
            if max(abs(a - b) for a, b in zip(r.angles(), start)) > 300:
                raise StopError('Arm hat sich vor dem Start bewegt.')

    # --- Moduswechsel ---------------------------------------------------------
    def enable_motors():
        deadline = r.clock() + 3.0
        while not motors_enabled(r.latest):
            if r.clock() > deadline:
                raise StopError('Motoren lassen sich nicht freigeben.')
            log('Motoren freigeben ...')
            r.enable_all()
            r.read_for(0.3)
        r.read_for(0.3)

    def switch_to_can():
        if r.mode != 0x02:              # im Teach-Modus keine Freigabe senden
            enable_motors()
        hold = clamp_sdk(r.angles())
        r.send_target(hold)
        r.set_can_movej(args.speed)
        r.send_target(hold)
        r.read_for(1.5)
        return r.mode == 0x01 and r.latest[0x2A1][2] == 0x01

    if r.mode != 0x01 or r.latest[0x2A1][2] != 0x01 or not motors_enabled(r.latest):
        log('Wechsel in CAN-Steuerung / MOVE_J ...')
        ok = switch_to_can()
        if not ok:
            if not args.allow_reset:
                raise StopError(f'Arm bleibt in Modus {CTRL_MODES.get(r.mode, r.mode)}; Reset nicht erlaubt (--no-reset).')
            log('Arm reagiert nicht. Reset laut SDK (Motoren kurz stromlos, Arm kann absacken) ...')
            report['reset_sent'] = True
            r.send(0x150, [0x02, 0, 0, 0, 0, 0, 0, 0])
            r.read_for(2.0)
            after = r.angles()
            report['after_reset_millideg'] = after
            report['status_after_reset'] = r.latest[0x2A1].hex(' ')
            log('Nach Reset [Grad]: ' + ', '.join(f'{a / 1000:.2f}' for a in after)
                + f' | Status {r.latest[0x2A1].hex(" ")}')
            check_pose(after, r.limits, args.max_start + 10)
            if not switch_to_can():
                raise StopError(f'Moduswechsel fehlgeschlagen, Status {r.latest[0x2A1].hex(" ")}.')
    enable_motors()
    log('CAN-Steuerung aktiv, Motoren freigegeben.')
    report['status_ready'] = r.latest[0x2A1].hex(' ')

    # --- Fahrt ----------------------------------------------------------------
    r.latch_faults = True
    target = clamp_sdk(r.angles())
    cycle = 0.1
    step = max(1, round(args.deg_per_s * 1000 * cycle))
    n_cycle = 0
    begin = r.clock()
    settled = None
    last_print = -1
    while True:
        r.read_for(cycle)
        now = r.clock()
        n_cycle += 1
        if now - begin > args.timeout:
            raise StopError(f'Zeitlimit {args.timeout} s erreicht.')
        if r.mode != 0x01:
            raise StopError('Arm hat die CAN-Steuerung verlassen.')
        actual = r.angles()
        err = max(abs(a - t) for a, t in zip(actual, target))
        if err > args.max_tracking * 1000:
            raise StopError(f'Nachlauffehler {err / 1000:.2f} Grad > {args.max_tracking} Grad.')
        target = ramp(target, step)
        r.send_target(target)
        if n_cycle % 10 == 1:
            r.set_can_movej(args.speed)
        report['trace'].append({'t': round(now - begin, 2), 'actual': actual, 'target': target})
        if int(now - begin) != last_print:
            last_print = int(now - begin)
            log(f'  t={now - begin:4.1f}s  Ist: ' + ', '.join(f'{a / 1000:6.2f}' for a in actual))
        if target == [0] * 6 and max(abs(a) for a in actual) <= args.tolerance * 1000:
            settled = settled or now
            if now - settled >= 1.0:
                report['final_millideg'] = actual
                report['completed'] = True
                log('Nullstellung erreicht: ' + ', '.join(f'{a / 1000:.2f}' for a in actual))
                return
        else:
            settled = None


class GsUsbBus:
    """candleLight-Adapter. Ein eigener Lesethread holt die Frames laufend vom USB ab (ca. 3200/s),
    auch waehrend gesendet wird. Vorher wurde nur zwischen den Sendebefehlen gelesen; bei langsamem
    Rechner (Akku) liefen die Puffer ueber und seltene Frames (0x261-0x266) fehlten bis zu 1 s."""

    def __init__(self, dev=None):
        import collections
        import threading
        if dev is None:
            dev = self._open()
        self.dev = dev
        self.queue = collections.deque(maxlen=50000)
        self.error = None
        self.stats = {'rx': 0, 'overflow': 0}
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._thread.start()

    def _open(self):
        import libusb_package
        from gs_usb.gs_usb import GsUsb
        from gs_usb.constants import GS_CAN_MODE_HW_TIMESTAMP
        devices = list(libusb_package.find(find_all=True, idVendor=0x1D50, idProduct=0x606F))
        if len(devices) != 1:
            raise StopError(f'Genau ein candleLight-Adapter erforderlich, gefunden: {len(devices)}')
        self.raw = devices[0]
        dev = GsUsb(self.raw)
        if not dev.set_bitrate(1_000_000):
            raise StopError('CAN-Bitrate konnte nicht gesetzt werden.')
        dev.start(GS_CAN_MODE_HW_TIMESTAMP)
        return dev

    def _rx_loop(self):
        from gs_usb.gs_usb_frame import GsUsbFrame, GS_USB_NONE_ECHO_ID
        while not self._stop.is_set():
            frame = GsUsbFrame()
            try:
                if not self.dev.read(frame, timeout_ms=5):
                    continue
            except Exception as exc:          # USB-Fehler beim Lesen
                if self._stop.is_set():
                    return
                self.error = f'USB-Lesefehler: {exc}'
                return
            if frame.is_error_frame:
                self.error = 'CAN-Fehlerframe empfangen.'
                continue
            if (frame.echo_id != GS_USB_NONE_ECHO_ID or frame.is_extended_id
                    or frame.is_remote_frame or frame.can_dlc != 8):
                continue
            if len(self.queue) == self.queue.maxlen:
                self.stats['overflow'] += 1
            self.queue.append((frame.arbitration_id, bytes(frame.data[:8])))
            self.stats['rx'] += 1

    def recv(self, timeout_ms):
        if self.error:
            raise StopError(self.error)
        deadline = time.monotonic() + timeout_ms / 1000
        while True:
            try:
                return self.queue.popleft()
            except IndexError:
                if time.monotonic() >= deadline:
                    return None
                time.sleep(0.0005)

    def send(self, can_id, data):
        import usb.core
        from gs_usb.gs_usb_frame import GsUsbFrame
        frame = GsUsbFrame(can_id=can_id, data=list(data))
        last = None
        for attempt in range(5):
            try:
                self.dev.send(frame)
                return
            except usb.core.USBError as exc:
                last = exc
                time.sleep(0.01)
        raise StopError(f'USB-Senden fehlgeschlagen: {last}')

    def close(self):
        self._stop.set()
        self._thread.join(timeout=1.0)
        try:
            self.dev.stop()
        finally:
            raw = getattr(self, 'raw', None)
            if raw is not None:
                import usb.util
                usb.util.dispose_resources(raw)


def save(report):
    d = ROOT / 'reports-history'
    d.mkdir(exist_ok=True)
    p = d / (datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ') + '-go-zero.json')
    p.write_text(json.dumps(report, indent=1), encoding='utf-8')
    return p


def parse(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--execute', action='store_true', help='Reale Fahrt (sonst Offline-Vorschau)')
    ap.add_argument('--yes', action='store_true', help='Ohne Texteingabe starten (Countdown bleibt)')
    ap.add_argument('--speed', type=int, default=10, help='Geschwindigkeit in %% (1-30, Standard 10)')
    ap.add_argument('--deg-per-s', type=float, default=1.0, help='Zielrampe Grad/s (Standard 1.0, max 5)')
    ap.add_argument('--max-start', type=float, default=30.0, help='Max. Startabstand je Gelenk in Grad')
    ap.add_argument('--max-tracking', type=float, default=3.0, help='Max. Nachlauffehler in Grad')
    ap.add_argument('--tolerance', type=float, default=0.3, help='Zieltoleranz in Grad')
    ap.add_argument('--timeout', type=float, default=60.0)
    ap.add_argument('--no-reset', dest='allow_reset', action='store_false',
                    help='Keinen Reset senden, falls der Arm nicht in CAN wechselt')
    a = ap.parse_args(argv)
    a.speed = max(1, min(30, a.speed))
    a.deg_per_s = max(0.1, min(5.0, a.deg_per_s))
    a.max_start = max(1.0, min(45.0, a.max_start))
    return a


def main(argv=None):
    args = parse(argv)
    if not args.execute:
        print('OFFLINE-VORSCHAU, kein Hardwarezugriff.')
        print(f'Ziel 0 Grad an allen 6 Gelenken, Rampe {args.deg_per_s} Grad/s, Geschwindigkeit {args.speed} %,')
        print(f'Startabstand max. {args.max_start} Grad, Reset bei Bedarf: {"ja" if args.allow_reset else "nein"}.')
        print('Reale Fahrt: START_NULLFAHRT.cmd oder --execute --yes')
        return 0
    print('REALE ROBOTERBEWEGUNG. Strg+C ist KEIN Not-Halt.')
    if not args.yes and input('Zum Start NULL eingeben: ').strip().upper() != 'NULL':
        print('Abgebrochen.')
        return 1
    report = {'time_utc': datetime.now(timezone.utc).isoformat(), 'args': vars(args),
              'completed': False, 'trace': []}
    bus = robot = None
    code = 0
    try:
        bus = GsUsbBus()
        robot = Robot(bus)
        run(robot, args, report)
    except (Exception, KeyboardInterrupt) as exc:
        report['error'] = str(exc) or 'Strg+C'
        print('GESTOPPT:', report['error'])
        print('Es werden keine weiteren Ziele gesendet. Motoren bleiben im aktuellen Zustand.')
        code = 2
    finally:
        if robot is not None:
            report['sent_frames'] = robot.sent[-200:]
        if bus is not None:
            bus.close()
        print('Protokoll:', save(report))
    return code


if __name__ == '__main__':
    raise SystemExit(main())
