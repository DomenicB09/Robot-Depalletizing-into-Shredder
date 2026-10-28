"""Simulierter PiPER auf CAN-Ebene fuer die Offline-Tests (kein Hardwarezugriff)."""
import struct
import sys
import go_zero as gz  # noqa: F401  (Pfad via conftest)


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


class SimArm:
    """Teach-Modus ignoriert 0x151 bis Reset; danach Standby, Freigabe, CAN, Gelenke folgen."""

    def __init__(self, clock, angles, mode=0x02, answer_limits=False, needs_reset=True, sag=3000, enabled=True):
        self.c = clock
        self.angles = list(angles)
        self.mode = mode
        self.move = 0x00
        self.enabled = enabled
        self.target = None
        self.answer_limits = answer_limits
        self.needs_reset = needs_reset
        self.sag = sag
        self.queue = []
        self.next_fb = 0.0

    def send(self, can_id, data):
        if can_id == 0x472 and self.answer_limits:
            self.queue.append((0x473, bytes([data[0]]) + struct.pack('>hhH', 1500, -1500, 3000) + b'\0'))
        elif can_id == 0x151:
            if self.mode == 0x02 and self.needs_reset:
                return
            if self.enabled:
                self.mode, self.move = data[0], data[1]
        elif can_id == 0x150 and data[0] == 0x02:
            self.mode, self.move, self.enabled = 0x00, 0x00, False
            self.angles = [a - self.sag if i in (1,) else a for i, a in enumerate(self.angles)]
            self.angles[1] = max(self.angles[1], 0)
        elif can_id == 0x471 and data[1] == 0x02:
            self.enabled = True
        elif 0x155 <= can_id <= 0x157:
            if self.target is None:
                self.target = list(self.angles)
            i = (can_id - 0x155) * 2
            self.target[i:i + 2] = struct.unpack('>ii', data)

    def recv(self, timeout_ms):
        self.c.t += 0.002
        if self.queue:
            return self.queue.pop(0)
        if self.c.t >= self.next_fb:
            self.next_fb = self.c.t + 0.01
            if self.mode == 0x01 and self.enabled and self.target:
                self.angles = [a + max(-40, min(40, t - a)) for a, t in zip(self.angles, self.target)]
            fb = [(0x2A1, bytes([self.mode, 0, self.move, 0, 0, 0, 0, 0]))]
            for k, i in ((0x2A5, 0), (0x2A6, 2), (0x2A7, 4)):
                fb.append((k, struct.pack('>ii', *self.angles[i:i + 2])))
            for k in range(0x261, 0x267):
                fb.append((k, bytes([0, 0xe6, 0, 0x1e, 0x19, 0x40 if self.enabled else 0, 0, 0])))
            self.queue.extend(fb[1:])
            return fb[0]
        return None


def scenario(name, start, expect_ok, **kw):
    c = Clock()
    arm = SimArm(c, start, **kw)
    r = gz.Robot(arm, clock=c)
    args = gz.parse(['--execute', '--yes'])
    rep = {'trace': []}
    try:
        gz.run(r, args, rep, log=lambda *a: None, countdown=True)
        ok = rep.get('completed')
        msg = f"final={[round(a/1000,2) for a in rep['final_millideg']]} t={c.t:.1f}s reset={rep.get('reset_sent', False)}"
    except gz.StopError as e:
        ok, msg = False, f'STOP: {e}'
    status = 'PASS' if bool(ok) == expect_ok else 'FAIL'
    print(f'{status} {name}: {msg}')
    return status == 'PASS'



class FastArm(SimArm):
    def __init__(self, *a, rate=1500, block_joint=None, gripper=True, **kw):
        super().__init__(*a, **kw)
        self.rate = rate
        self.block_joint = block_joint
        self.gripper = gripper
        self.gw = 0

    def send(self, can_id, data):
        if can_id == 0x159:
            self.gw = struct.unpack('>i', data[0:4])[0]
            return
        super().send(can_id, data)

    def recv(self, timeout_ms):
        f = super().recv(timeout_ms)
        if f and f[0] == 0x2A1:
            if self.mode == 0x01 and self.enabled and self.target:
                new = []
                for i, (a, t) in enumerate(zip(self.angles, self.target)):
                    if i == self.block_joint and abs(a) > 10000:
                        new.append(a)
                    else:
                        new.append(a + max(-self.rate, min(self.rate, t - a)))
                self.angles = new
            for i in range(6):
                self.queue.append((0x251 + i, struct.pack('>hhi', 500, 1200, 0)))
            if self.gripper:
                self.queue.append((0x2A8, struct.pack('>ihBB', self.gw, 0, 0, 0)))
        return f


