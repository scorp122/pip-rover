"""Drive the screens over the USB console (keys 1-7) and print the health
lines the firmware logs 4 s after each screen change.  python tools/measure.py"""
import sys, time, serial
from serial.tools import list_ports

esp = [p.device for p in list_ports.comports() if p.vid == 0x303A]
if not esp:
    raise SystemExit("no Espressif USB serial port found")
s = serial.Serial()
s.port = sys.argv[1] if len(sys.argv) > 1 else esp[0]
s.baudrate = 115200
s.timeout = 0.2
s.dtr = False
s.rts = False
s.open()

def listen(seconds):
    buf = b""
    end = time.time() + seconds
    while time.time() < end:
        buf += s.read(4096)
    return buf.decode("utf-8", errors="replace")

out = listen(1.0)
for key in "2345671":
    s.write(key.encode())
    out += listen(6.5)
s.close()
for line in out.splitlines():
    if any(k in line for k in (" ui: ", "imu:", "gps:", "board:", "camera:", "cam_hal", "sccb", "rror", "abort", "Guru", "W (")):
        print(line.strip()[:260])
