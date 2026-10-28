"""Nur lesen: 5 s CAN mitschneiden, Fehlerframes zaehlen, Status/Winkel/Motorstatus ausgeben."""
from collections import Counter
from datetime import datetime, timezone
import json
import struct
import time
from pathlib import Path

import libusb_package
import usb.util
from gs_usb.gs_usb import GsUsb
from gs_usb.gs_usb_frame import GsUsbFrame, GS_USB_NONE_ECHO_ID
from gs_usb.constants import GS_CAN_MODE_HW_TIMESTAMP


def main(seconds=5):
    raw = list(libusb_package.find(find_all=True, idVendor=0x1D50, idProduct=0x606F))[0]
    dev = GsUsb(raw)
    latest, ids, errs = {}, Counter(), []
    try:
        dev.set_bitrate(1_000_000)
        dev.start(GS_CAN_MODE_HW_TIMESTAMP)
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            f = GsUsbFrame()
            if not dev.read(f, timeout_ms=10):
                continue
            if f.echo_id != GS_USB_NONE_ECHO_ID:
                continue
            if f.is_error_frame:
                errs.append({'id': hex(f.arbitration_id), 'data': bytes(f.data[:8]).hex(' ')})
                continue
            ids[hex(f.arbitration_id)] += 1
            latest[f.arbitration_id] = bytes(f.data[:8])
    finally:
        dev.stop()
        usb.util.dispose_resources(raw)
    rep = {'time_utc': datetime.now(timezone.utc).isoformat(), 'error_frames': len(errs),
           'error_samples': errs[:10], 'frames_by_id': dict(sorted(ids.items()))}
    if 0x2A1 in latest:
        rep['status'] = latest[0x2A1].hex(' ')
    if all(k in latest for k in (0x2A5, 0x2A6, 0x2A7)):
        rep['angles_deg'] = [v / 1000 for k in (0x2A5, 0x2A6, 0x2A7) for v in struct.unpack('>ii', latest[k])]
    rep['motor_low_spd'] = {hex(k): latest[k].hex(' ') for k in range(0x261, 0x267) if k in latest}
    Path(__file__).with_name('bus_diag_report.json').write_text(json.dumps(rep, indent=1))
    print(json.dumps(rep, indent=1))
    print('\nERGEBNIS:', 'Bus sauber (0 Fehlerframes)' if not errs else f'{len(errs)} Fehlerframes - Verkabelung pruefen')


if __name__ == '__main__':
    main()
