"""Kamera-Schnappschuss: Farbbild + Tiefenbild (auf das Farbbild ausgerichtet) der RealSense.

Speichert nach kamera/<zeit>/: color.npy (RGB), depth_mm.npy (Median ueber mehrere Bilder,
0 = keine Messung), info.json (Modell, USB, Intrinsik, Schwerkraft falls IMU vorhanden).
Bewegt den Roboter nicht.
"""
from datetime import datetime
import json
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parent
OUT = ROOT / 'kamera'


def intr(p):
    i = p.as_video_stream_profile().get_intrinsics()
    return {'width': i.width, 'height': i.height, 'fx': i.fx, 'fy': i.fy, 'ppx': i.ppx, 'ppy': i.ppy,
            'model': str(i.model), 'coeffs': list(i.coeffs)}


def gravity(rs, serial):
    """Mittelwert des Beschleunigungssensors (nur D435i/D455), sonst None."""
    pipe = rs.pipeline()
    cfg = rs.config()
    cfg.enable_device(serial)
    cfg.enable_stream(rs.stream.accel)
    try:
        pipe.start(cfg)
    except RuntimeError:
        return None
    acc = []
    try:
        t0 = time.monotonic()
        while len(acc) < 100 and time.monotonic() - t0 < 5:
            fs = pipe.wait_for_frames(2000)
            for f in fs:
                if f.is_motion_frame():
                    d = f.as_motion_frame().get_motion_data()
                    acc.append((d.x, d.y, d.z))
    finally:
        pipe.stop()
    if not acc:
        return None
    n = len(acc)
    return [sum(a[k] for a in acc) / n for k in range(3)]


def main():
    try:
        import numpy as np
        import pyrealsense2 as rs
    except ImportError as exc:
        print(f'FEHLT: {exc.name}. Erst den Auftrag kamera_setup ausfuehren.', flush=True)
        return 2
    devs = list(rs.context().query_devices())
    if not devs:
        print('Keine RealSense gefunden. USB-Kabel und Port pruefen (USB 3, blauer Port).', flush=True)
        return 3
    dev = devs[0]
    info = {}
    for key in ('name', 'serial_number', 'firmware_version', 'usb_type_descriptor', 'product_line'):
        ci = getattr(rs.camera_info, key)
        if dev.supports(ci):
            info[key] = dev.get_info(ci)
    print('Kamera:', info, flush=True)
    usb3 = info.get('usb_type_descriptor', '3').startswith('3')
    if not usb3:
        print('WARNUNG: Kamera haengt an USB 2 -> nur 640x480. Fuer volle Aufloesung USB-3-Port nutzen.', flush=True)
    w, h, fps = (1280, 720, 15) if usb3 else (640, 480, 15)

    pipe = rs.pipeline()
    cfg = rs.config()
    cfg.enable_device(info['serial_number'])
    cfg.enable_stream(rs.stream.depth, w, h, rs.format.z16, fps)
    cfg.enable_stream(rs.stream.color, w, h, rs.format.rgb8, fps)
    prof = pipe.start(cfg)
    try:
        sensor = prof.get_device().first_depth_sensor()
        scale = sensor.get_depth_scale()
        if sensor.supports(rs.option.emitter_enabled):
            sensor.set_option(rs.option.emitter_enabled, 1)
        align = rs.align(rs.stream.color)
        for _ in range(45):                       # Belichtung einschwingen lassen
            pipe.wait_for_frames(5000)
        depths, color = [], None
        for _ in range(15):
            fs = align.process(pipe.wait_for_frames(5000))
            d, c = fs.get_depth_frame(), fs.get_color_frame()
            if not d or not c:
                continue
            depths.append(np.asanyarray(d.get_data()).astype(np.float32) * scale * 1000.0)
            color = np.asanyarray(c.get_data()).copy()
            cprof = c.get_profile()
            dprof = d.get_profile()
    finally:
        pipe.stop()
    if color is None:
        print('Keine Bilder erhalten.', flush=True)
        return 4
    stack = np.stack(depths)
    stack[stack == 0] = np.nan
    depth = np.nan_to_num(np.nanmedian(stack, axis=0), nan=0.0).astype(np.uint16)

    info['depth_scale_m'] = scale
    info['color_intrinsics'] = intr(cprof)
    info['depth_aligned_to_color'] = True
    info['frames'] = len(depths)
    info['gravity_cam'] = gravity(rs, info['serial_number'])
    valid = depth > 0
    info['depth_valid_fraction'] = float(valid.mean())
    info['depth_mm_center'] = int(depth[h // 2, w // 2])
    if valid.any():
        info['depth_mm_p5_p50_p95'] = [float(x) for x in np.percentile(depth[valid], [5, 50, 95])]

    stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    out = OUT / stamp
    out.mkdir(parents=True, exist_ok=True)
    np.save(out / 'color.npy', color)
    np.save(out / 'depth_mm.npy', depth)
    (out / 'info.json').write_text(json.dumps(info, indent=1), encoding='utf-8')
    (OUT / 'letzter.txt').write_text(stamp, encoding='utf-8')
    print(json.dumps({k: v for k, v in info.items() if k != 'color_intrinsics'}, indent=1), flush=True)
    print(f'Gespeichert: kamera/{stamp}', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
