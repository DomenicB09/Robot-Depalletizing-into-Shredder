"""Ziel 1: fester Ablauf. Alle Wuerfel von festen Positionen greifen und in den Eimer werfen.

Ablauf je Wuerfel:
  Ausgangspose -> ueber Wuerfel (OMPL) -> Greifer auf -> senkrecht absenken (kartesisch)
  -> Greifer zu -> Wuerfel anhaengen -> senkrecht anheben -> ueber Eimer (OMPL, Wuerfel wird
  mitgeprueft) -> Greifer auf -> Wuerfel entfernen
Jedes ausgefuehrte Segment wird anschliessend Punkt fuer Punkt von MoveIt auf Kollision geprueft.
Ergebnis: JSON-Protokoll (inkl. aller Gelenkbahnen) fuer Bericht und MuJoCo-Nachpruefung.

Start:  ros2 launch piper_depal ziel1_sim.launch.py
"""
import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import sys
import time

import rclpy
from ament_index_python.packages import get_package_share_directory

from piper_depal import scene as sc
from piper_depal.moveit_client import MoveItClient, MoveItError, deg


def seeds_for(cfg, xyz):
    """Startwerte fuer IK (aus der Arbeitsraumanalyse): Ellenbogen oben, Gelenk 4/6 nahe 0."""
    yaw = math.atan2(xyz[1], xyz[0])
    out = [[yaw, math.radians(j2), math.radians(j3), 0.0, math.radians(j5), 0.0]
           for j2, j3, j5 in ((90, -60, 55), (100, -70, 60), (80, -78, 62), (72, -78, 55), (75, -95, 65))]
    out.append(deg(cfg['motion']['home_joints_deg']))
    return out


def move_robust(mi, cfg, target, label, retries=3):
    """OMPL ist zufallsbasiert: bei Fehlschlag neu planen, zuletzt ueber die Ausgangspose ausweichen.
    MoveIt prueft jede Bahn vor der Ausfuehrung selbst und verwirft kollidierende Bahnen."""
    last = None
    for k in range(retries):
        try:
            mi.move_joints(target, label if k == 0 else f'{label} (Versuch {k + 1})')
            return
        except MoveItError as exc:
            last = exc
    mi.move_joints(deg(cfg['motion']['home_joints_deg']), f'{label}: Umweg Ausgangspose')
    try:
        mi.move_joints(target, f'{label}: ab Ausgangspose')
    except MoveItError:
        raise MoveItError(f'{label}: keine kollisionsfreie Bahn gefunden ({last})')


def ik_first(mi, cfg, poses, label):
    """Erste erreichbare Pose aus einer Liste (z. B. Abwurf mit abnehmender Neigung)."""
    for k, pose in enumerate(poses):
        try:
            return k, mi.ik(*pose, seeds=seeds_for(cfg, pose[0]))
        except MoveItError:
            continue
    raise MoveItError(f'{label}: keine erreichbare Pose')


def run(node, cfg, n_cubes=None, check_every=2, log=print):
    world = sc.build(cfg)
    mi = MoveItClient(node, cfg)
    mi.wait_ready()
    try:
        mi.clear_attached()          # Reste eines abgebrochenen Laufs entfernen
    except MoveItError:
        pass
    mi.add_boxes(sc.planning_obstacles(world) + world.cubes)   # ADD ersetzt gleichnamige Objekte
    log(f'Szene: {len(world.obstacles)} Hindernisse, {len(world.cubes)} Wuerfel')

    home = deg(cfg['motion']['home_joints_deg'])
    report = {'time_utc': datetime.now(timezone.utc).isoformat(), 'cubes': [], 'collisions_found': 0}
    g = cfg['gripper']
    cubes = world.cubes[:n_cubes] if n_cubes else world.cubes
    t_all = time.monotonic()

    def segment(fn, *a, **kw):
        n0 = len(mi.executed)
        fn(*a, **kw)
        lim = math.radians(cfg['motion'].get('j6_limit_deg', 120)) + 1e-3
        for entry in mi.executed[n0:]:          # alle in diesem Schritt ausgefuehrten Bahnen
            j6 = max(abs(p[5]) for p in entry['points_rad'])
            entry['max_abs_j6_deg'] = round(math.degrees(j6), 1)
            if j6 > lim:
                raise MoveItError(f"{entry['segment']}: Gelenk 6 bis {math.degrees(j6):.0f} Grad "
                                  f"(Grenze {cfg['motion']['j6_limit_deg']})")
            bad = mi.check_executed(entry, every=check_every)
            entry['collision_check'] = 'OK' if not bad else bad
            if bad:
                report['collisions_found'] += len(bad)
                raise MoveItError(f"{entry['segment']}: Kollision in ausgefuehrter Bahn {bad[0]}")

    segment(mi.move_joints, home, 'Ausgangspose')
    for i, cube in enumerate(cubes, 1):
        t0 = time.monotonic()
        res = {'cube': cube.name, 'position': cube.center, 'yaw_deg': math.degrees(cube.yaw), 'ok': False}
        try:
            wp = sc.plan_cube(world, cube)
            res['finger_angle_deg'] = round(math.degrees(wp['finger_angle']), 1)
            pre_j = mi.ik(*wp['pre'], seeds=seeds_for(cfg, wp['pre'][0]))
            segment(move_robust, mi, cfg, pre_j, f'{cube.name}: anfahren')
            mi.gripper(g['open'], f'{cube.name}: oeffnen')
            mi.remove_objects([cube.name])                   # Backen duerfen den Wuerfel beruehren
            segment(mi.move_cartesian, *wp['grasp'], f'{cube.name}: absenken')
            mi.gripper(wp['gripper_close'], f'{cube.name}: greifen')
            # Im Greifer 2 mm ueber der Auflage modellieren: sonst zaehlt das Aufliegen auf der
            # Palette im ersten Punkt des Anhebens als Kontakt.
            held = sc.Box(cube.name, cube.size, (cube.center[0], cube.center[1], cube.center[2] + 0.002), cube.yaw)
            mi.attach(held)
            segment(mi.move_cartesian, *wp['lift'], f'{cube.name}: anheben')
            k, drop_j = ik_first(mi, cfg, wp['drops'], f'{cube.name}: Abwurf')
            res['drop_pitch_deg'] = wp['drop_pitches'][k]
            segment(move_robust, mi, cfg, drop_j, f'{cube.name}: zum Eimer')
            mi.gripper(g['open'], f'{cube.name}: loslassen')
            mi.detach_and_delete(cube.name)
            res['ok'] = True
        except MoveItError as exc:
            res['error'] = str(exc)
            log(f'[{i}/{len(cubes)}] {cube.name}: FEHLER {exc}')
            report['cubes'].append(res)
            break
        res['duration_s'] = round(time.monotonic() - t0, 1)
        report['cubes'].append(res)
        log(f'[{i}/{len(cubes)}] {cube.name} im Eimer ({res["duration_s"]} s)')
    else:
        segment(mi.move_joints, home, 'zurueck zur Ausgangspose')

    report['success_count'] = sum(c['ok'] for c in report['cubes'])
    report['target_count'] = len(cubes)
    report['passed'] = report['success_count'] == len(cubes) and report['collisions_found'] == 0
    report['duration_s'] = round(time.monotonic() - t_all, 1)
    report['segments'] = mi.executed
    report['scene'] = cfg
    return report


def main(argv=None):
    argv = rclpy.utilities.remove_ros_args(argv if argv is not None else sys.argv)[1:]
    ap = argparse.ArgumentParser(description='Ziel 1: fester Pick-and-Place-Ablauf')
    ap.add_argument('--scene', default=str(Path(get_package_share_directory('piper_depal')) / 'config' / 'ziel1_scene.yaml'))
    ap.add_argument('--cubes', type=int, default=0, help='nur die ersten N Wuerfel (0 = alle)')
    ap.add_argument('--report', default='ziel1_report.json')
    args = ap.parse_args(argv)
    rclpy.init()
    node = rclpy.create_node('ziel1_pick_place')
    code = 1
    try:
        report = run(node, sc.load_config(args.scene), args.cubes or None,
                     log=lambda m: node.get_logger().info(m))
        Path(args.report).write_text(json.dumps(report, indent=1), encoding='utf-8')
        node.get_logger().info(
            f"ERGEBNIS: {report['success_count']}/{report['target_count']} Wuerfel, "
            f"Kollisionen: {report['collisions_found']}, Dauer {report['duration_s']} s -> "
            f"{'BESTANDEN' if report['passed'] else 'NICHT BESTANDEN'} | Protokoll: {Path(args.report).resolve()}")
        code = 0 if report['passed'] else 2
    except MoveItError as exc:
        node.get_logger().error(str(exc))
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return code


if __name__ == '__main__':
    raise SystemExit(main())
