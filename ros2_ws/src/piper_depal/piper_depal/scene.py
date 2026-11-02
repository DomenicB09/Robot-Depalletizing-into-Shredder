"""Szenenbeschreibung fuer Ziel 1 (reines Python, ohne ROS testbar)."""
from dataclasses import dataclass
import math
from pathlib import Path

import yaml


@dataclass
class Box:
    name: str
    size: tuple      # (x, y, z) Kantenlaengen
    center: tuple    # (x, y, z) Mittelpunkt
    yaw: float = 0.0  # Drehung um die Hochachse [rad]


@dataclass
class Scene:
    cfg: dict
    obstacles: list   # Box (Brett, Palette, Eimerwaende)
    cubes: list       # Box (Objekte, die gegriffen werden)
    drop_point: tuple  # Mitte der Eimeroeffnung (x, y, z Oberkante)


def load_config(path):
    return yaml.safe_load(Path(path).read_text(encoding='utf-8'))


def build(cfg):
    obstacles = []
    b = cfg['board']
    obstacles.append(Box('board', tuple(b['size']), (b['center_xy'][0], b['center_xy'][1], -b['size'][2] / 2)))
    p = cfg['pallet']
    obstacles.append(Box('pallet', tuple(p['size']), (p['center_xy'][0], p['center_xy'][1], p['size'][2] / 2)))
    k = cfg['bin']
    (ix, iy), h, w = k['inner_size'], k['height'], k['wall']
    cx, cy = k['center_xy']
    obstacles += [
        Box('bin_bottom', (ix + 2 * w, iy + 2 * w, w), (cx, cy, w / 2)),
        Box('bin_wall_front', (w, iy + 2 * w, h), (cx + ix / 2 + w / 2, cy, h / 2)),
        Box('bin_wall_back', (w, iy + 2 * w, h), (cx - ix / 2 - w / 2, cy, h / 2)),
        Box('bin_wall_left', (ix, w, h), (cx, cy + iy / 2 + w / 2, h / 2)),
        Box('bin_wall_right', (ix, w, h), (cx, cy - iy / 2 - w / 2, h / 2)),
    ]
    c = cfg['cubes']
    s = c['size']
    z = p['size'][2] + s / 2
    yaw = math.radians(c.get('yaw_deg', 0.0))
    cubes = [Box(f'cube_{i:02d}', (s, s, s), (x, y, z), yaw)
             for i, (x, y) in enumerate((x, y) for x in c['rows_x'] for y in c['cols_y'])]
    return Scene(cfg, obstacles, cubes, (cx, cy, h))


def padded(box, pad):
    """Hindernis fuer die Planung vergroessern (nur seitlich und nach oben, Boden bleibt)."""
    sx, sy, sz = box.size
    x, y, z = box.center
    return Box(box.name, (sx + 2 * pad, sy + 2 * pad, sz + pad), (x, y, z + pad / 2))


def planning_obstacles(scene):
    pad = scene.cfg['motion'].get('bin_padding', 0.0)
    return [padded(b, pad) if b.name.startswith('bin_') else b for b in scene.obstacles]


def _mat_to_quat(m):
    tr = m[0][0] + m[1][1] + m[2][2]
    if tr > 0:
        S = math.sqrt(tr + 1.0) * 2
        return ((m[2][1] - m[1][2]) / S, (m[0][2] - m[2][0]) / S, (m[1][0] - m[0][1]) / S, 0.25 * S)
    if m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        S = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2
        return (0.25 * S, (m[0][1] + m[1][0]) / S, (m[0][2] + m[2][0]) / S, (m[2][1] - m[1][2]) / S)
    if m[1][1] > m[2][2]:
        S = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2
        return ((m[0][1] + m[1][0]) / S, 0.25 * S, (m[1][2] + m[2][1]) / S, (m[0][2] - m[2][0]) / S)
    S = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2
    return ((m[0][2] + m[2][0]) / S, (m[1][2] + m[2][1]) / S, 0.25 * S, (m[1][0] - m[0][1]) / S)


# Gelenk 6 am echten Arm (02.11.2026): blockiert bei ca. -97 Grad (Kollisions-/Blockierschutz),
# obwohl das SDK +-120 Grad erlaubt. Bahnen deshalb nur mit |J6| <= J6_LIMIT_DEG.
# Zusammenhang aus dem Lauf vom 28.10. (senkrecht greifen): J6 = J1 - 90 Grad - psi,
# also J6 = 0 bei psi = Richtung zum Wuerfel - 90 Grad.
J6_ZERO_FINGER_OFFSET = -math.pi / 2     # Backenrichtung bei J6 = 0, relativ zur radialen Richtung
DROP_ROLL = math.pi / 2                  # Drehung um die Greiferachse ueber dem Eimer -> J6 nahe 0


def gripper_axes(psi, pitch_deg, roll=0.0):
    """Achsen von link6 (Spalten x, y, z): Greifer zeigt in Richtung psi und ist um pitch nach unten
    geneigt (90 = senkrecht nach unten, 0 = waagerecht). x-Achse waagerecht quer.
    Die Backen schliessen entlang der y-Achse von link6; bei pitch 90 liegt sie in Richtung psi (+180).
    roll dreht x/y um die Greiferachse z (aendert Gelenk 6 um roll)."""
    p = math.radians(pitch_deg)
    z = (math.cos(p) * math.cos(psi), math.cos(p) * math.sin(psi), -math.sin(p))
    x = (math.sin(psi), -math.cos(psi), 0.0)
    y = (z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0])
    if roll:
        c, s = math.cos(roll), math.sin(roll)
        x, y = (tuple(c * a + s * b for a, b in zip(x, y)), tuple(-s * a + c * b for a, b in zip(x, y)))
    return x, y, z


def gripper_quat(psi, pitch_deg, roll=0.0):
    x, y, z = gripper_axes(psi, pitch_deg, roll)
    m = [[x[0], y[0], z[0]], [x[1], y[1], z[1]], [x[2], y[2], z[2]]]
    return _mat_to_quat(m)


def link6_pose_for_tcp(tcp_xyz, psi, pitch_deg, tcp_offset, roll=0.0):
    """link6-Pose, damit die Greifermitte (TCP) bei tcp_xyz liegt."""
    _, _, z = gripper_axes(psi, pitch_deg, roll)
    pos = tuple(t - tcp_offset * a for t, a in zip(tcp_xyz, z))
    return pos, gripper_quat(psi, pitch_deg, roll)


def finger_angle(cube, prefer):
    """Richtung (rad), entlang der die Backen schliessen: senkrecht zu einer Wuerfelkante
    (cube.yaw + k * 90 Grad), davon die Lage naechst an prefer (prefer = Backenrichtung bei J6 = 0)."""
    best = None
    for k in range(4):
        a = cube.yaw + k * math.pi / 2
        # Voller Kreis statt 180 Grad: die Backen sind zwar symmetrisch, Gelenk 6 aber nicht
        # (psi und psi + 180 Grad liegen 180 Grad auseinander, eine davon oft ausserhalb der Grenzen).
        diff = abs((a - prefer + math.pi) % (2 * math.pi) - math.pi)
        if best is None or diff < best[0] - 1e-9:
            best = (diff, a)
    return best[1]


def finger_axis_world(psi, pitch_deg=90):
    return gripper_axes(psi, pitch_deg)[1]


DROP_PITCHES = (90, 75, 60, 45, 30, 15, 0)   # steilste erreichbare Neigung ueber dem Eimer wird gewaehlt


def plan_cube(scene, cube):
    """Wegpunkte (link6-Posen) fuer einen Wuerfel. Greifen senkrecht von oben; ueber dem Eimer
    darf der Greifer geneigt sein (Gelenk 5 kippt nur +-70 Grad, senkrecht ist dort nicht erreichbar)."""
    g, mo = scene.cfg['gripper'], scene.cfg['motion']
    x, y, z = cube.center
    z += g.get('grasp_above_center', 0.0)
    # Senkrecht von oben: Drehung um die Hochachse frei waehlbar -> Backen an den Wuerfelkanten ausrichten
    psi = finger_angle(cube, prefer=math.atan2(y, x) + J6_ZERO_FINGER_OFFSET)   # |J6| <= 45 Grad
    t = g['tcp_offset']
    grasp = link6_pose_for_tcp((x, y, z), psi, 90, t)
    pre = link6_pose_for_tcp((x, y, z + mo['approach_height']), psi, 90, t)
    lift = link6_pose_for_tcp((x, y, z + mo['lift_height']), psi, 90, t)
    bx, by, top = scene.drop_point
    dz = top + mo['drop_clearance'] + cube.size[2] / 2
    bpsi = math.atan2(by, bx)
    drops = [link6_pose_for_tcp((bx, by, dz), bpsi, p, t, DROP_ROLL) for p in DROP_PITCHES]
    close = max(0.0, cube.size[1] / 2 - g['grasp_margin'])
    return {'pre': pre, 'grasp': grasp, 'lift': lift, 'drops': drops, 'drop_pitches': DROP_PITCHES,
            'gripper_close': close, 'finger_angle': psi}
