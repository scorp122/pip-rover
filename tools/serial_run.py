"""Talk to the robot over its USB console.

    python tools/serial_run.py <keys> <seconds> [--all] [--thumb out.png]

Sends the given console keys (see README: 1-7 screens, t self-test, F vision
thumbnail, i I2C scan, x stop, V vision on/off), then prints what comes back
for the given time. Without --all only test results, health lines, warnings
and errors are shown. --thumb decodes a vision thumbnail dump ("F") into a
PNG with the detected floor edge drawn on it.
"""
import sys
import time

import serial
from serial.tools import list_ports


def main():
    keys = sys.argv[1] if len(sys.argv) > 1 else ""
    secs = float(sys.argv[2]) if len(sys.argv) > 2 else 10
    show_all = "--all" in sys.argv
    thumb = sys.argv[sys.argv.index("--thumb") + 1] if "--thumb" in sys.argv else None
    esp = [p.device for p in list_ports.comports() if p.vid == 0x303A]
    if not esp:
        raise SystemExit("no Espressif USB serial port found")
    s = serial.Serial()
    s.port = esp[0]
    s.baudrate = 115200
    s.timeout = 0.2
    s.write_timeout = 1.0   # a robot that stopped reading must not hang this tool
    s.dtr = False
    s.rts = False
    s.open()
    buf = b""
    end = time.time() + 0.5
    while time.time() < end:
        buf += s.read(4096)
    for k in keys:
        if k == "_":
            time.sleep(1.0)
            continue
        try:
            s.write(k.encode())
        except serial.SerialTimeoutException:
            print("key %r not accepted: the console is not reading" % k)
            break
        time.sleep(0.15)
    end = time.time() + secs
    while time.time() < end:
        buf += s.read(8192)
        if b"SELFTEST DONE" in buf or b"SELFTEST REFUSED" in buf:
            end = min(end, time.time() + 0.5)
    s.close()
    lines = buf.decode("utf-8", errors="replace").splitlines()
    keep = ("TEST ", "SELFTEST", " ui: ", "E (", "W (", "Guru", "abort", "Backtrace", "I2C devices", "VIS ", "THUMB F",
            "net:", "drive:", "motors:", "battery:", "brain:", "camera:", "pca9685:", "SIM ")
    rows, vis_rows, in_thumb, w, h = [], None, False, 0, 0
    for l in lines:
        t = l.strip()
        if t.startswith("THUMB BEGIN"):
            in_thumb = True
            _, _, w, h = t.split()
            w, h = int(w), int(h)
            continue
        if t.startswith("THUMB END"):
            in_thumb = False
            continue
        if in_thumb:
            if len(t) == w * 6:
                rows.append(bytes.fromhex(t))
            continue
        if t.startswith("VISROWS"):
            vis_rows = [int(v) for v in t.split()[1:]]
            continue
        if show_all or any(k in t for k in keep):
            print(t[:300])
    if thumb:
        if len(rows) != h or not h:
            print("thumbnail incomplete: %d of %d rows" % (len(rows), h))
            return
        from PIL import Image, ImageDraw
        im = Image.frombytes("RGB", (w, h), b"".join(rows)).resize((w * 8, h * 8), Image.NEAREST)
        if vis_rows:
            d = ImageDraw.Draw(im)
            pts = [(x * 8 + 4, (h - vis_rows[x]) * 8) for x in range(len(vis_rows))]
            d.line(pts, fill=(60, 255, 140), width=3)
            d.rectangle([w * 3 // 8 * 8, (h - 11) * 8, w * 5 // 8 * 8, (h - 1) * 8], outline=(255, 213, 74), width=2)
        im.save(thumb)
        print("thumbnail saved:", thumb)


main()
