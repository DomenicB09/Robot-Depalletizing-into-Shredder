"""Hilfsfunktionen: PiPER-Modell (MuJoCo Menagerie) laden, Pose setzen, rendern."""
import os
os.environ.setdefault('MUJOCO_GL', 'osmesa')
os.environ.setdefault('PYOPENGL_PLATFORM', 'osmesa')
import math
from pathlib import Path
import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
SCENE = HERE / 'ext/mujoco_menagerie/agilex_piper/scene.xml'


def load():
    m = mujoco.MjModel.from_xml_path(str(SCENE))
    m.vis.global_.offwidth, m.vis.global_.offheight = 1600, 1200
    d = mujoco.MjData(m)
    return m, d


def set_pose(m, d, deg, gripper_m=0.0):
    d.qpos[:] = 0
    for i, a in enumerate(deg):
        d.qpos[i] = math.radians(a)
    d.qpos[6] = gripper_m
    d.qpos[7] = -gripper_m
    mujoco.mj_forward(m, d)


def renderer(m, w=640, h=480):
    return mujoco.Renderer(m, h, w)


def camera(azimuth=135, elevation=-20, distance=0.9, lookat=(0.05, 0, 0.18)):
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.azimuth, cam.elevation, cam.distance = azimuth, elevation, distance
    cam.lookat[:] = lookat
    return cam


def render(r, d, cam, show_collision=False):
    opt = mujoco.MjvOption()
    if show_collision:
        opt.geomgroup[3] = 1
    r.update_scene(d, camera=cam, scene_option=opt)
    return r.render()
