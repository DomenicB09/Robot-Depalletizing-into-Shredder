"""Unabhaengige Nachpruefung eines Ziel-1-Laufs (MoveIt-Protokoll) mit dem MuJoCo-Modell.

Spielt alle ausgefuehrten Gelenkbahnen nach und misst mit den exakten 3D-Netzen:
  - Selbstabstand des Arms (nicht benachbarte Glieder)
  - Abstand Arm <-> Brett, Palette, Eimer, liegende Wuerfel
  - Abstand gehaltener Wuerfel <-> Umgebung
Optional: Video (--video ziel1.mp4).

  python ziel1_replay.py ../ros2_ws/ziel1_report.json --video ziel1.mp4
"""
import argparse
import json
import math
import sys
from pathlib import Path

import fcl
import numpy as np

import sim_lib as S
import collide as C

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'ros2_ws' / 'src' / 'piper_depal'))
from piper_depal import scene as sc   # noqa: E402  (reines Python, kein ROS noetig)

GRIPPER_LINKS = {'link6', 'link7', 'link8'}
ROBOT_LINKS = ['link2', 'link3', 'link4', 'link5', 'link6', 'link7', 'link8']   # Fuss/link1 stehen fest auf dem Brett
CONTACT_MM = 0.5     # darunter: Kollision
TIGHT_MM = 3.0       # darunter: knapp (Warnung)


def rot_z(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def box_obj(box):
    return fcl.CollisionObject(fcl.Box(*box.size), fcl.Transform(rot_z(box.yaw), np.array(box.center, float)))


ALIGN_MAX_DEG = 2.0   # Backen max. so schief zur Wuerfelkante / Greifer max. so schief zur Senkrechten


class Replay:
    def __init__(self, report):
        self.world = sc.build(report['scene'])
        self.m, self.d = S.load()
        self.c = C.Checker(self.m, self.d)
        self.obstacles = {b.name: box_obj(b) for b in self.world.obstacles}
        self.cubes = {b.name: b for b in self.world.cubes}
        self.on_pallet = set(self.cubes)
        self.held = None          # (name, R_rel, t_rel) relativ zu link6
        self.b6 = self.c.bid['link6']
        import mujoco
        self.j7 = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_JOINT, 'joint7')
        self.grasps = []

    def grasp_alignment(self, cube):
        """Am Greifpunkt messen: Neigung des Greifers zur Senkrechten und Winkel der Backenachse
        zur naechsten Wuerfelkanten-Normalen (unabhaengig von der Planungsrechnung)."""
        R6, _ = self.link6()
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, -R6[2, 2]))))
        ax = np.array(self.d.xaxis[self.j7])
        a = math.degrees(math.atan2(ax[1], ax[0]) - self.cubes[cube].yaw)
        edge = abs((a + 45) % 90 - 45)
        return round(tilt, 2), round(edge, 2)

    def link6(self):
        return np.array(self.d.xmat[self.b6]).reshape(3, 3), np.array(self.d.xpos[self.b6])

    def held_obj(self):
        name, Rr, tr = self.held
        R6, p6 = self.link6()
        box = self.cubes[name]
        return fcl.CollisionObject(fcl.Box(*box.size), fcl.Transform(R6 @ Rr, p6 + R6 @ tr))

    def held_pose(self):
        name, Rr, tr = self.held
        R6, p6 = self.link6()
        return R6 @ Rr, p6 + R6 @ tr

    def check_pose(self, q, target, lifting=False):
        S.set_pose(self.m, self.d, [math.degrees(v) for v in q])
        self_d, pair, _, _ = self.c.check()
        req = fcl.DistanceRequest()
        best = (self_d * 1000, f'{pair[0]}<->{pair[1]}')
        robot = {n: self.c._obj(n) for n in ROBOT_LINKS}
        env = dict(self.obstacles)
        for name in self.on_pallet:
            env[name] = box_obj(self.cubes[name])
        for ln, ro in robot.items():
            for en, eo in env.items():
                if en == target and ln in GRIPPER_LINKS:
                    continue      # Backen umschliessen den Zielwuerfel beim Greifen
                dist = fcl.distance(ro, eo, req, fcl.DistanceResult()) * 1000
                if dist < best[0]:
                    best = (dist, f'{ln}<->{en}')
        if self.held:
            ho = self.held_obj()
            for en, eo in env.items():
                if en == self.held[0] or (lifting and en == 'pallet'):
                    continue    # beim senkrechten Anheben liegt der Wuerfel anfangs auf der Palette auf
                dist = fcl.distance(ho, eo, req, fcl.DistanceResult()) * 1000
                if dist < best[0]:
                    best = (dist, f'{self.held[0]}(gehalten)<->{en}')
        return best

    def run(self, report, frame_cb=None, every=1):
        rows = []
        for seg in report['segments']:
            label = seg['segment']
            cube = label.split(':')[0] if label.startswith('cube_') else None
            if cube and ': anheben' in label and self.held is None:
                # Wuerfel wurde am Ende von "absenken" gegriffen
                R6, p6 = self.link6()
                c = np.array(self.cubes[cube].center)
                self.held = (cube, R6.T, R6.T @ (c + [0, 0, 0.002] - p6))
                self.on_pallet.discard(cube)
            worst = (math.inf, '')
            for i, q in enumerate(seg['points_rad']):
                if i % every and i != len(seg['points_rad']) - 1:
                    continue
                res = self.check_pose(q, cube, lifting=': anheben' in label)
                if res[0] < worst[0]:
                    worst = res
                if frame_cb:
                    frame_cb(self, label, res)
            if cube and label.endswith(': absenken'):
                tilt, edge = self.grasp_alignment(cube)
                ok = tilt <= ALIGN_MAX_DEG and edge <= ALIGN_MAX_DEG
                self.grasps.append({'cube': cube, 'neigung_grad': tilt, 'backen_zu_kante_grad': edge,
                                    'ergebnis': 'OK' if ok else 'SCHIEF'})
            rows.append({'segment': label, 'min_abstand_mm': round(worst[0], 1), 'paar': worst[1],
                         'ergebnis': 'KOLLISION' if worst[0] <= CONTACT_MM else ('KNAPP' if worst[0] < TIGHT_MM else 'OK')})
            if cube and (': zum Eimer' in label or ': ab Ausgangspose' in label) and self.held:
                last_seg_for_cube = not any(s['segment'].startswith(cube) and s is not seg and
                                            report['segments'].index(s) > report['segments'].index(seg)
                                            for s in report['segments'])
                if last_seg_for_cube:
                    self.held = None    # losgelassen -> faellt in den Eimer
        return rows


def scene_xml(world):
    """MuJoCo-Szene: PiPER + Brett/Palette/Eimer + bewegliche Wuerfel (mocap) fuer das Video."""
    base = S.SCENE.parent
    geoms = []
    colors = {'board': '0.85 0.72 0.5 1', 'pallet': '0.6 0.45 0.25 1'}
    for b in world.obstacles:
        rgba = colors.get(b.name, '0.25 0.45 0.75 0.85')
        geoms.append(f'<geom type="box" size="{b.size[0]/2} {b.size[1]/2} {b.size[2]/2}" '
                     f'pos="{b.center[0]} {b.center[1]} {b.center[2]}" rgba="{rgba}" contype="0" conaffinity="0"/>')
    for b in world.cubes:
        geoms.append(f'<body name="{b.name}" mocap="true" pos="{b.center[0]} {b.center[1]} {b.center[2]}" '
                     f'euler="0 0 {b.yaw}">'
                     f'<geom type="box" size="{b.size[0]/2} {b.size[1]/2} {b.size[2]/2}" rgba="0.9 0.3 0.2 1" '
                     f'contype="0" conaffinity="0"/></body>')
    return f'''<mujoco model="ziel1">
  <include file="{base / 'piper.xml'}"/>
  <statistic center="0.2 0 0.15" extent="0.6"/>
  <visual><global offwidth="1600" offheight="1200" azimuth="150" elevation="-25"/>
    <headlight diffuse="0.6 0.6 0.6" ambient="0.3 0.3 0.3"/></visual>
  <asset><texture type="skybox" builtin="gradient" rgb1="0.75 0.8 0.9" rgb2="0.2 0.25 0.35" width="256" height="256"/>
    <texture type="2d" name="fl" builtin="checker" rgb1="0.82 0.82 0.8" rgb2="0.72 0.72 0.7" width="300" height="300"/>
    <material name="fl" texture="fl" texrepeat="6 6"/></asset>
  <worldbody><light pos="0.3 0 1.5" dir="0 0 -1" directional="true"/>
    <geom name="floor" type="plane" size="2 2 0.05" pos="0 0 -0.018" material="fl"/>
    {"".join(geoms)}
  </worldbody>
</mujoco>'''


def render_video(report, out_path, every=2, size=(800, 608), replay=None):
    import mujoco
    from PIL import Image, ImageDraw, ImageFont
    import imageio.v2 as iio
    world = sc.build(report['scene'])
    xml = S.SCENE.parent / '_ziel1_scene.xml'
    xml.write_text(scene_xml(world))
    vm = mujoco.MjModel.from_xml_path(str(xml))
    vd = mujoco.MjData(vm)
    r = mujoco.Renderer(vm, size[1], size[0])
    cam = S.camera(azimuth=150, elevation=-28, distance=1.15, lookat=(0.18, -0.03, 0.12))
    try:
        font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf', 20)
    except OSError:
        font = ImageFont.load_default()
    mocap = {b.name: vm.body(b.name).mocapid[0] for b in world.cubes}
    done = [0]
    writer = iio.get_writer(out_path, fps=30, codec='libx264', quality=7)

    def cb(rep, label, res):
        vd.qpos[:6] = rep.d.qpos[:6]
        gw = 0.03 if any(k in label for k in ('absenken', 'anfahren')) else 0.019
        vd.qpos[6], vd.qpos[7] = gw, -gw
        for name, mid in mocap.items():
            if rep.held and rep.held[0] == name:
                R, p = rep.held_pose()
                vd.mocap_pos[mid] = p
                q = np.zeros(4)
                mujoco.mju_mat2Quat(q, R.flatten())
                vd.mocap_quat[mid] = q
            elif name not in rep.on_pallet:
                vd.mocap_pos[mid] = [0, 0, -1]      # im Eimer
        mujoco.mj_forward(vm, vd)
        r.update_scene(vd, camera=cam)
        im = Image.fromarray(r.render())
        dr = ImageDraw.Draw(im, 'RGBA')
        in_bin = len(world.cubes) - len(rep.on_pallet) - (1 if rep.held else 0)
        dr.rectangle([0, 0, size[0], 40], fill=(0, 0, 0, 150))
        dr.text((12, 9), f'{label}', font=font, fill=(255, 255, 255))
        txt = f'im Eimer: {in_bin}/{len(world.cubes)}   min. Abstand {res[0]:.0f} mm'
        dr.text((size[0] - dr.textlength(txt, font=font) - 12, 9), txt, font=font, fill=(255, 255, 255))
        writer.append_data(np.asarray(im))

    rows = (replay or Replay(report)).run(report, frame_cb=cb, every=every)
    writer.close()
    xml.unlink()
    return rows


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('report')
    ap.add_argument('--video')
    ap.add_argument('--every', type=int, default=1, help='nur jeden n-ten Bahnpunkt pruefen')
    a = ap.parse_args()
    report = json.loads(Path(a.report).read_text(encoding='utf-8'))
    rep = Replay(report)
    rows = render_video(report, a.video, every=max(a.every, 2), replay=rep) if a.video else rep.run(report, every=a.every)
    worst = min(rows, key=lambda r: r['min_abstand_mm'])
    for r in rows:
        print(f"{r['ergebnis']:<10} {r['segment']:<34} {r['min_abstand_mm']:7.1f} mm  {r['paar']}")
    n_bad = sum(r['ergebnis'] == 'KOLLISION' for r in rows)
    n_tight = sum(r['ergebnis'] == 'KNAPP' for r in rows)
    print()
    print(f"{len(rows)} Bahnen, {n_bad} mit Kollision, {n_tight} knapp (< {TIGHT_MM:.0f} mm). "
          f"Engste Stelle: {worst['min_abstand_mm']} mm ({worst['paar']}, {worst['segment']})")
    print('\nGreifausrichtung (gemessen am Greifpunkt):')
    for g in rep.grasps:
        print(f"{g['ergebnis']:<10} {g['cube']}: Greifer {g['neigung_grad']:.2f} Grad zur Senkrechten, "
              f"Backen {g['backen_zu_kante_grad']:.2f} Grad zur Wuerfelkante")
    n_skew = sum(g['ergebnis'] != 'OK' for g in rep.grasps)
    print(f"{len(rep.grasps)} Griffe, {n_skew} schief (> {ALIGN_MAX_DEG} Grad)")
    return 1 if n_bad or n_skew else 0


if __name__ == '__main__':
    raise SystemExit(main())
