"""Bodenschablone 1:1 aus der Ziel-1-Szene erzeugen (PDF).

  python tools/make_template.py                 # -> docs/schablone_ziel1_A4.pdf + _1zu1.pdf
  python tools/make_template.py --scene andere.yaml

A4-Version: auf "Tatsaechliche Groesse / 100 %" drucken, an den Kreuzen aneinanderkleben.
Jede Seite hat einen 10-cm-Pruefbalken: nachmessen, bevor ihr klebt.
"""
import argparse
import math
import sys
from pathlib import Path

from reportlab.lib.pagesizes import A4
from reportlab.lib.units import mm
from reportlab.pdfgen import canvas

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'ros2_ws' / 'src' / 'piper_depal'))
from piper_depal import scene as sc  # noqa: E402

# Roboterfuss (aus dem 3D-Modell): Gelenk-1-Achse = Ursprung, Fuss reicht 5,5 cm nach hinten, 4 cm nach vorne/seitlich
FOOT = (-0.055, 0.04, -0.04, 0.04)   # x_min, x_max, y_min, y_max [m]
MARGIN = 0.03


def extent(world):
    xs, ys = [FOOT[0], FOOT[1]], [FOOT[2], FOOT[3]]
    for b in world.obstacles + world.cubes:
        if b.name == 'board':
            continue
        xs += [b.center[0] - b.size[0] / 2, b.center[0] + b.size[0] / 2]
        ys += [b.center[1] - b.size[1] / 2, b.center[1] + b.size[1] / 2]
    return min(xs) - MARGIN, max(xs) + MARGIN, min(ys) - MARGIN, max(ys) + MARGIN


class Drawing:
    """Weltkoordinaten (m) -> Papier (pt). Blickrichtung von oben: +x (vorne) zeigt nach oben, +y nach links."""

    def __init__(self, c, x0, y0, ox, oy):
        self.c, self.x0, self.y0, self.ox, self.oy = c, x0, y0, ox, oy

    def p(self, x, y):
        return self.ox + (self.y0 - y) * 1000 * mm, self.oy + (x - self.x0) * 1000 * mm

    def rect(self, cx, cy, sx, sy, yaw=0.0, fill=None, width=0.8):
        c, s = math.cos(yaw), math.sin(yaw)
        pts = [(cx + c * dx - s * dy, cy + s * dx + c * dy)
               for dx, dy in ((-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2), (-sx / 2, sy / 2))]
        path = self.c.beginPath()
        path.moveTo(*self.p(*pts[0]))
        for q in pts[1:]:
            path.lineTo(*self.p(*q))
        path.close()
        self.c.setLineWidth(width)
        if fill:
            self.c.setFillColorRGB(*fill)
        self.c.drawPath(path, stroke=1, fill=1 if fill else 0)
        self.c.setFillColorRGB(0, 0, 0)

    def text(self, x, y, t, size=8, center=True):
        self.c.setFont('Helvetica', size)
        px, py = self.p(x, y)
        (self.c.drawCentredString if center else self.c.drawString)(px, py - size / 3, t)


def draw_scene(d, world, xr, yr):
    c = d.c
    # 5-cm-Raster mit Beschriftung
    c.setStrokeColorRGB(0.85, 0.85, 0.85)
    c.setLineWidth(0.3)
    gx = math.floor(xr[0] / 0.05) * 0.05
    while gx <= xr[1]:
        c.line(*d.p(gx, yr[0]), *d.p(gx, yr[1]))
        gx += 0.05
    gy = math.floor(yr[0] / 0.05) * 0.05
    while gy <= yr[1]:
        c.line(*d.p(xr[0], gy), *d.p(xr[1], gy))
        gy += 0.05
    c.setStrokeColorRGB(0, 0, 0)
    # Roboterfuss + Achsen
    d.rect((FOOT[0] + FOOT[1]) / 2, 0, FOOT[1] - FOOT[0], FOOT[3] - FOOT[2], fill=(0.8, 0.8, 0.8), width=1.2)
    c.setLineWidth(1.0)
    c.line(*d.p(-0.02, 0), *d.p(0.02, 0))
    c.line(*d.p(0, -0.02), *d.p(0, 0.02))
    c.setStrokeColorRGB(0.8, 0, 0)
    c.line(*d.p(0, 0), *d.p(0.07, 0))
    c.line(*d.p(0.07, 0), *d.p(0.06, 0.006))
    c.line(*d.p(0.07, 0), *d.p(0.06, -0.006))
    c.setStrokeColorRGB(0, 0, 0)
    d.text(0.085, 0, 'x vorne (Greifer bei Nullstellung)', 7)
    d.text(-0.03, 0, 'ROBOTERFUSS', 7)
    d.text(-0.045, 0, 'Kreuz = Achse Gelenk 1', 6)
    for b in world.obstacles:
        if b.name == 'pallet':
            d.rect(b.center[0], b.center[1], b.size[0], b.size[1], fill=(0.93, 0.85, 0.7), width=1.2)
            d.text(b.center[0] + b.size[0] / 2 - 0.008, b.center[1],
                   f'PALETTE {b.size[0]*100:.0f} x {b.size[1]*100:.0f} cm, {b.size[2]*100:.0f} cm hoch', 7)
    k = world.cfg['bin']
    (ix, iy), w = k['inner_size'], k['wall']
    cx, cy = k['center_xy']
    d.rect(cx, cy, ix + 2 * w, iy + 2 * w, fill=(0.75, 0.85, 1.0), width=1.2)
    d.rect(cx, cy, ix, iy, fill=(1, 1, 1), width=0.6)
    d.text(cx + 0.02, cy, f'BEHAELTER innen {ix*100:.0f} x {iy*100:.0f} cm', 7)
    d.text(cx, cy, f'{k["height"]*100:.0f} cm hoch, oben offen', 7)
    for i, b in enumerate(world.cubes):
        d.rect(b.center[0], b.center[1], b.size[0], b.size[1], b.yaw, fill=(0.95, 0.55, 0.45), width=0.8)
        d.text(b.center[0], b.center[1], str(i), 9)


def scale_bar(c, x, y):
    c.setLineWidth(1)
    c.line(x, y, x + 100 * mm, y)
    for t in (0, 50, 100):
        c.line(x + t * mm, y - 2 * mm, x + t * mm, y + 2 * mm)
    c.setFont('Helvetica', 7)
    c.drawString(x, y + 3 * mm, 'Pruefbalken: muss genau 10,0 cm lang sein')


def single_page(world, path):
    x0, x1, y0, y1 = extent(world)
    w, h = (y1 - y0) * 1000 * mm + 30 * mm, (x1 - x0) * 1000 * mm + 40 * mm
    c = canvas.Canvas(str(path), pagesize=(w, h))
    d = Drawing(c, x0, y1, 15 * mm, 25 * mm)
    draw_scene(d, world, (x0, x1), (y0, y1))
    scale_bar(c, 15 * mm, 10 * mm)
    c.setFont('Helvetica-Bold', 10)
    c.drawString(15 * mm, h - 10 * mm, 'Ziel 1 - Bodenschablone 1:1 (aus ziel1_scene.yaml)')
    c.showPage()
    c.save()


def tiled(world, path):
    x0, x1, y0, y1 = extent(world)
    pw, ph = A4
    m = 12 * mm
    tw, th = (pw - 2 * m) / mm / 1000, (ph - 2 * m - 14 * mm) / mm / 1000   # nutzbare Flaeche je Seite [m]
    ncol = math.ceil((y1 - y0) / tw)
    nrow = math.ceil((x1 - x0) / th)
    c = canvas.Canvas(str(path), pagesize=A4)
    for r in range(nrow):
        for col in range(ncol):
            ty1 = y1 - col * tw          # linker Rand dieser Kachel (y gross = links)
            tx0 = x0 + r * th            # unterer Rand dieser Kachel
            d = Drawing(c, tx0, ty1, m, m + 14 * mm)
            c.saveState()
            p = c.beginPath()
            p.rect(m, m + 14 * mm, tw * 1000 * mm, th * 1000 * mm)
            c.clipPath(p, stroke=1, fill=0)
            draw_scene(d, world, (tx0, tx0 + th), (ty1 - tw, ty1))
            c.restoreState()
            # Passkreuze an den Ecken
            for px, py in ((m, m + 14 * mm), (pw - m, m + 14 * mm), (m, ph - m), (pw - m, ph - m)):
                c.line(px - 4 * mm, py, px + 4 * mm, py)
                c.line(px, py - 4 * mm, px, py + 4 * mm)
            c.setFont('Helvetica-Bold', 9)
            c.drawString(m, m + 5 * mm, f'Seite Zeile {nrow - r} / Spalte {col + 1}  (Zeile 1 = vorne, Spalte 1 = links)')
            scale_bar(c, pw - m - 100 * mm, m + 4 * mm)
            c.showPage()
    c.save()
    return nrow * ncol


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--scene', default=str(ROOT / 'ros2_ws/src/piper_depal/config/ziel1_scene.yaml'))
    ap.add_argument('--out', default=str(ROOT / 'docs'))
    a = ap.parse_args()
    world = sc.build(sc.load_config(a.scene))
    out = Path(a.out)
    single_page(world, out / 'schablone_ziel1_1zu1.pdf')
    n = tiled(world, out / 'schablone_ziel1_A4.pdf')
    print(f'Schablonen erzeugt: {out}/schablone_ziel1_1zu1.pdf, {out}/schablone_ziel1_A4.pdf ({n} Seiten A4)')


if __name__ == '__main__':
    main()
