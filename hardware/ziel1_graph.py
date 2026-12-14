"""Wegenetz aus einem bestandenen Simulationslauf.

Jede gepruefte Bahn verbindet zwei Posen. Daraus entsteht ein kleines Netz:

  AUSGANGSPOSE --(Rueckweg rueckwaerts)--> EIMER --(anfahren i)--> UEBER_i
  UEBER_i --(absenken)--> GREIF_i --(anheben)--> GEHOBEN_i --(zum Eimer)--> EIMER

Fahrten zwischen Posen (z. B. "von der Ausgangspose ueber Wuerfel 4") laufen nur ueber
Transferbahnen (anfahren, Umweg, Rueckweg), vorwaerts oder rueckwaerts. Die Bahnen hinunter
zur Palette werden nie als Transfer benutzt: dort koennen noch Wuerfel stehen.
Rueckwaerts gefahren ist eine gepruefte Bahn genauso kollisionsfrei (gleiche Posen).
"""
import heapq
import re
import json
import math
from pathlib import Path

import go_zero as gz

J6_LIMIT = 90000                       # J6 blockiert real bei ca. -97 Grad (02.11.2026)
SAME_POSE = 1000                       # Posen innerhalb 1 Grad gelten als gleich [mdeg]


def to_millideg(points_rad):
    out = []
    for p in points_rad:
        q = [round(math.degrees(v) * 1000) for v in p]
        q = gz.clamp_sdk(q) if all(abs(a - b) <= 500 for a, b in zip(q, gz.clamp_sdk(q))) else q
        gz.joint_frames(q)             # wirft bei Verletzung der SDK-Grenzen
        if abs(q[5]) > J6_LIMIT:
            raise gz.StopError(f'Gelenk 6 = {q[5] / 1000:.1f} Grad, real nur +-{J6_LIMIT / 1000:.0f} Grad freigegeben. '
                               'Bahnen mit aktueller Simulation neu erzeugen.')
        out.append(q)
    return out


def path_length(pts):
    return sum(max(abs(b - a) for a, b in zip(p, q)) for p, q in zip(pts, pts[1:])) / 1000


def load_report(path):
    rep = json.loads(Path(path).read_text(encoding='utf-8'))
    if not rep.get('passed') or rep.get('collisions_found'):
        raise gz.StopError('Simulationslauf ist nicht bestanden, Bahnen werden nicht gefahren.')
    return rep


class Roadmap:
    def __init__(self, rep):
        self.poses = []                # Knoten: Gelenkwinkel [mdeg]
        self.transfer = []             # (a, b, name, pts)
        self.cube = {}                 # i -> {'ueber', 'greif', 'gehoben', 'absenken', 'anheben', 'zum_eimer'}
        self.home = self.eimer = None
        for s in rep['segments']:
            name = s['segment']
            if name == 'Ausgangspose':                 # Null -> Ausgangspose, faehrt motor_test.move
                continue
            pts = to_millideg(s['points_rad'])
            a, b = self._node(pts[0]), self._node(pts[-1])
            if name.startswith('zurueck'):
                self.home, self.eimer = b, a
                self.transfer.append((a, b, name, pts))
                continue
            i = int(name[5:7])
            kind = re.sub(r'\s*\(Versuch \d+\)$', '', name.split(':', 1)[1].strip())   # Wiederholungen in der Planung
            c = self.cube.setdefault(i, {})
            if kind.startswith('anfahren'):
                self.transfer.append((a, b, name, pts))
                if 'Umweg' not in kind:
                    c['ueber'] = b
            elif kind == 'absenken':
                c['greif'], c['absenken'] = b, (name, pts)
            elif kind == 'anheben':
                c['gehoben'], c['anheben'] = b, (name, pts)
            elif kind == 'zum Eimer':
                c['zum_eimer'] = (name, pts)
                self.eimer = self.eimer if self.eimer is not None else b
        if self.home is None:
            raise gz.StopError('Im Simulationslauf fehlt der Rueckweg zur Ausgangspose.')
        missing = [i for i, c in self.cube.items() if len(c) < 6]
        if missing:
            raise gz.StopError(f'Unvollstaendige Bahnen fuer Wuerfel {missing}.')

    @property
    def cubes(self):
        return sorted(self.cube)

    def _node(self, q):
        for k, p in enumerate(self.poses):
            if max(abs(x - y) for x, y in zip(p, q)) <= SAME_POSE:
                return k
        self.poses.append(q)
        return len(self.poses) - 1

    def nearest(self, q):
        k = min(range(len(self.poses)), key=lambda k: max(abs(x - y) for x, y in zip(self.poses[k], q)))
        return k, max(abs(x - y) for x, y in zip(self.poses[k], q)) / 1000

    def route(self, a, b):
        """Kuerzester Weg (Gelenkweg) ueber Transferbahnen -> [(name, pts), ...]."""
        if a == b:
            return []
        adj = {}
        for x, y, name, pts in self.transfer:
            w = path_length(pts)
            adj.setdefault(x, []).append((y, w, name, pts))
            adj.setdefault(y, []).append((x, w, name + ' (rueckwaerts)', pts[::-1]))
        best = {a: 0.0}
        heap = [(0.0, a, [])]
        while heap:
            d, n, path = heapq.heappop(heap)
            if n == b:
                return path
            if d > best.get(n, math.inf):
                continue
            for m, w, name, pts in adj.get(n, []):
                if d + w < best.get(m, math.inf):
                    best[m] = d + w
                    heapq.heappush(heap, (d + w, m, path + [(name, pts)]))
        raise gz.StopError(f'Keine gepruefte Verbindung zwischen Pose {a} und {b}.')
