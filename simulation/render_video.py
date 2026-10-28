"""Rendert den Motortest-Ablauf als MP4/GIF und eine Kollisions-Gegenueberstellung."""
import json
import sys
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import sim_lib as S
from check_sequence import interpolate

sys.path.insert(0, str(S.HERE.parent / 'hardware'))
import motor_test as mt

W, H = 640, 480
try:
    FONT = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf', 18)
    SMALL = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', 14)
except OSError:
    FONT = SMALL = ImageFont.load_default()
COLORS = {'OK': (40, 170, 80), 'KNAPP': (230, 160, 20), 'KOLLISION': (220, 40, 40)}


def label(img, title, sub, verdict):
    im = Image.fromarray(img)
    dr = ImageDraw.Draw(im, 'RGBA')
    dr.rectangle([0, 0, W, 54], fill=(0, 0, 0, 150))
    dr.text((12, 6), title, font=FONT, fill=(255, 255, 255))
    dr.text((12, 31), sub, font=SMALL, fill=(220, 220, 220))
    if verdict:
        col = COLORS[verdict]
        tw = dr.textlength(verdict, font=FONT)
        dr.rounded_rectangle([W - tw - 30, 10, W - 10, 44], 8, fill=col + (230,))
        dr.text((W - tw - 20, 15), verdict, font=FONT, fill=(255, 255, 255))
    return im


def frames_for(seq, results, m, d, r, cam, step=3.0, gripper_seg=None):
    cur = [0] * 6
    out = []
    for (name, goal), res in zip(seq, results):
        sub = f"min. Abstand {res['min_selbstabstand_mm']:.0f} mm   Ziel {[int(round(g)) for g in goal]}"
        poses = list(interpolate(cur, goal, step)) + [goal] * 4
        for pose in poses:
            gw = 0.0
            if name == gripper_seg:
                gw = 0.035
            S.set_pose(m, d, pose, gw)
            out.append(label(S.render(r, d, cam), name, sub, res['ergebnis']))
        cur = goal
    return out


def main():
    res = json.load(open(S.HERE / 'check_results.json'))
    m, d = S.load()
    r = S.renderer(m, W, H)
    cam = S.camera(azimuth=60, elevation=-22, distance=1.05, lookat=(0.0, 0, 0.25))
    new = ([('Freifahren (J2/J3)', [0, 30, -60, 0, 0, 0]), ('Ausgangspose', mt.SAFE)]
           + mt.INDIVIDUAL + mt.COMBO + [('Greifer (Pose halten)', mt.SAFE)] + mt.HOME)
    frames = frames_for(new, res['neu_freiraum'], m, d, r, cam, gripper_seg='Greifer (Pose halten)')
    frames[0].save(S.HERE / 'motortest_neu.gif', save_all=True, append_images=frames[1::2][1:],
                   duration=60, loop=0, optimize=True)
    import imageio.v2 as iio
    with iio.get_writer(S.HERE / 'motortest_neu.mp4', fps=25, codec='libx264', quality=7) as w:
        for f in frames:
            w.append_data(np.asarray(f))
    # Gegenueberstellung: alter Ablauf J5 +45 in Nullpose vs neu in Ausgangspose
    cam2 = S.camera(azimuth=100, elevation=-12, distance=0.75, lookat=(0.05, 0, 0.2))
    tiles = []
    for pose, title, verdict in [([0, 0, 0, 0, 24, 0], 'ALT: Gelenk 5 = +24 Grad in Nullpose', 'KOLLISION'),
                                 ([0, 30, -60, 0, 40, 0], 'NEU: Gelenk 5 = +40 Grad aufgerichtet', 'OK')]:
        S.set_pose(m, d, pose)
        tiles.append(label(S.render(r, d, cam2), title, 'Handgelenk (link5) vs. Schultergehaeuse (link1)', verdict))
    g = Image.new('RGB', (W * 2, H))
    for i, t in enumerate(tiles):
        g.paste(t, (i * W, 0))
    g.save(S.HERE / 'vergleich_gelenk5.png')
    print('frames', len(frames))


if __name__ == '__main__':
    main()
