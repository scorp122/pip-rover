"""Render design-preview frames of every screen (numpy mirror of the firmware
drawing code + a rough PIL mock of the LVGL overlay). Preview data only."""
import math
import os
import sys
import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, os.path.dirname(__file__))
import g2
import pip as P
import scenes as S

OUT = os.path.join(os.path.dirname(__file__), "out")
os.makedirs(OUT, exist_ok=True)


class Imu:
    def __init__(self, **kw):
        self.ok = True
        self.lean_deg = 0.0
        self.pitch_deg = 0.0
        self.theta_deg = 0.0
        self.planar = 1.0
        self.up = [0.0, 1.0, 0.0]
        self.gyro_dps = 0.0
        self.jolt_g = 0.0
        self.still_s = 5.0
        self.__dict__.update(kw)


class Sat:
    def __init__(self, gnss, cno, elev, azim, used):
        self.gnss, self.cno, self.elev, self.azim, self.used = gnss, cno, elev, azim, used


class Gps:
    def __init__(self, **kw):
        self.state = P.GPS_SEARCHING
        self.pos_valid = False
        self.has_last = False
        self.alt_valid = False
        self.course_valid = False
        self.time_valid = False
        self.lat, self.lon = 0.0, 0.0
        self.alt_m = self.speed_mps = self.course_deg = self.hacc_m = self.pdop = 0.0
        self.num_sv = 3
        self.hour = self.min = self.sec = 0
        self.trip_m = 0.0
        self.rate_hz = 10.0
        self.sat_fresh = False
        self.sats = []
        self.sat_used = 0
        self.__dict__.update(kw)


class Ctx:
    def __init__(self, pip, imu, gps, t=0.0, dt=1 / 30.0, trail=(), cal_step=0, cal_prog=0.0):
        self.pip, self.imu, self.gps, self.t, self.dt = pip, imu, gps, t, dt
        self.trail, self.cal_step, self.cal_prog = list(trail), cal_step, cal_prog


def fix_gps(**kw):
    d = dict(state=P.GPS_FIX_3D, pos_valid=True, has_last=True, alt_valid=True, time_valid=True, hour=8, min=30,
             lat=51.47790, lon=0.00150, alt_m=46.0, speed_mps=1.3, course_deg=62.0, course_valid=True,
             hacc_m=2.1, pdop=1.4, num_sv=12, trip_m=2410.0)
    d.update(kw)
    return Gps(**d)


# ---------- LVGL overlay mock ----------
def font(sz):
    return ImageFont.load_default(size=sz)


def place(align, x, y, w, h):
    if align == "TL":
        return x, y
    if align == "TR":
        return 320 - w + x, y
    if align == "TM":
        return (320 - w) / 2 + x, y
    if align == "C":
        return (320 - w) / 2 + x, (240 - h) / 2 + y
    if align == "BR":
        return 320 - w + x, 240 - h + y
    raise ValueError(align)


def label(img, text, sz, color, align, x, y, chip=None, pad=(0, 0), radius=0, maxw=None):
    if not text:
        return
    d = ImageDraw.Draw(img, "RGBA")
    f = font(sz)
    lines = text.split("\n")
    if maxw:
        out = []
        for ln in lines:
            cur = ""
            for wd in ln.split(" "):
                t2 = (cur + " " + wd).strip()
                if d.textlength(t2, font=f) > maxw - 2 * pad[0] and cur:
                    out.append(cur)
                    cur = wd
                else:
                    cur = t2
            out.append(cur)
        lines = out
    lh = int(sz * 1.2)
    w = max(d.textlength(ln, font=f) for ln in lines) + 2 * pad[0]
    h = lh * len(lines) + 2 * pad[1]
    px, py = place(align, x, y, w, h)
    if chip is not None:
        d.rounded_rectangle([px, py, px + w, py + h], radius=min(radius, h / 2), fill=chip)
    for i, ln in enumerate(lines):
        d.text((px + pad[0], py + pad[1] + i * lh), ln, font=f, fill=color)


CHIP = (14, 24, 56, 165)
INK = (43, 58, 103)
WHITE = (255, 255, 255)
SCOL = {P.GPS_FIX_3D: (61, 219, 180), P.GPS_FIX_2D: (155, 225, 93), P.GPS_SEARCHING: (255, 201, 60),
        P.GPS_LOST: (255, 138, 60), P.GPS_NO_DATA: (255, 122, 122)}
SNAME = {P.GPS_FIX_3D: "3D fix", P.GPS_FIX_2D: "2D fix", P.GPS_SEARCHING: "Searching", P.GPS_LOST: "Signal lost",
         P.GPS_NO_DATA: "No GPS"}


def overlay(img, page, c):
    g, m, pip = c.gps, c.imu, c.pip
    chip = dict(chip=CHIP, pad=(9, 4), radius=13)
    if page == S.HOME:
        if g.state in (P.GPS_FIX_3D, P.GPS_FIX_2D):
            t = "@  %s fix  %d sats" % ("3D" if g.state == P.GPS_FIX_3D else "2D", g.num_sv)
        elif g.state == P.GPS_SEARCHING:
            t = "@  Searching  %d" % g.num_sv
        else:
            t = "!  " + SNAME[g.state]
        label(img, t, 14, SCOL[g.state], "TL", 8, 8, **chip)
        label(img, ("%.1f km/h" % (g.speed_mps * 3.6)) if g.pos_valid else "-- km/h", 14, WHITE, "TR", -8, 8, **chip)
        if pip.speech:
            label(img, pip.speech, 14, (27, 42, 73), "BR", -6, -(240 - 86), chip=(255, 255, 255, 240), pad=(9, 6),
                  radius=12, maxw=108)
    elif page == S.EXPLORER:
        label(img, ("%.1f" % (g.speed_mps * 3.6)) if g.pos_valid else "--", 36, INK, "TL", 12, 4)
        label(img, "km/h", 14, (138, 111, 60), "TL", 14, 44)
        label(img, ("^  %d m" % round(g.alt_m)) if g.alt_valid else "^  -- m", 14, INK, "TL", 12, 66)
        tr = "%d m" % g.trip_m if g.trip_m < 1000 else "%.2f km" % (g.trip_m / 1000)
        label(img, "Trip  " + tr, 14, INK, "TL", 12, 86)
        label(img, "N", 14, (224, 72, 60), "C", 228 - 160, 49 - 120)
        label(img, "E", 14, INK, "C", 263 - 160, 84 - 120)
        label(img, "S", 14, INK, "C", 228 - 160, 119 - 120)
        label(img, "W", 14, INK, "C", 193 - 160, 84 - 120)
        if g.course_valid:
            deg = int(round(g.course_deg)) % 360
            hd = "%s  %d°" % (["N", "NE", "E", "SE", "S", "SW", "W", "NW"][((deg + 22) // 45) % 8], deg)
        else:
            hd = "standing still" if g.pos_valid else "--"
        label(img, hd, 14, INK, "C", 228 - 160, 149 - 120)
        label(img, "%d sats  %s" % (g.num_sv, SNAME[g.state]), 12, SCOL[g.state], "TR", -5, 5, **chip)
        if g.pos_valid:
            co = "%.5f %s  %.5f %s" % (abs(g.lat), "N" if g.lat >= 0 else "S", abs(g.lon), "E" if g.lon >= 0 else "W")
        elif g.has_last:
            co = "last %.4f %s %.4f %s" % (abs(g.lat), "N" if g.lat >= 0 else "S", abs(g.lon), "E" if g.lon >= 0 else "W")
        else:
            co = "GPS not answering" if g.state == P.GPS_NO_DATA else "Waiting for a GPS fix"
        label(img, co, 12, INK, "C", 230 - 160, 218 - 120)
        if len(c.trail) < 2:
            label(img, "Move to draw your trail", 12, (169, 143, 92), "C", 230 - 160, 186 - 120)
    elif page == S.IMU:
        label(img, "Roll  %+d°" % round(m.lean_deg), 14, WHITE, "TL", 8, 8, **chip)
        label(img, "Pitch  %+d°" % round(pip.pitch_rel), 14, WHITE, "TR", -8, 8, **chip)
        st = "Spinning!" if m.gyro_dps > 230 else ("Shake!" if m.jolt_g > 0.6 else ("Steady" if m.still_s > 0.4 else "Moving"))
        label(img, st, 14, (140, 255, 176) if m.still_s > 0.4 else (255, 213, 74), "TM", 0, 8, **chip)
    elif page == S.RADAR:
        label(img, "N", 12, (143, 208, 255), "C", 104 - 160, 22 - 120)
        label(img, SNAME[g.state], 14, (11, 20, 55), "TL", 202, 8, chip=SCOL[g.state] + (255,), pad=(9, 4), radius=13)
        rows = ["Sats  %d / %d" % (g.sat_used, len(g.sats)) if g.sat_fresh else "Sats  %d" % g.num_sv,
                "%.1f km/h" % (g.speed_mps * 3.6) if g.pos_valid else "-- km/h",
                "Alt  %d m" % round(g.alt_m) if g.alt_valid else "Alt  --",
                "%.5f %s" % (abs(g.lat), "N") if g.pos_valid else "Lat  --",
                "%.5f %s" % (abs(g.lon), "E") if g.pos_valid else "Lon  --",
                "Acc  %.1f m" % g.hacc_m if g.pos_valid else "Acc  --",
                "DOP  %.1f" % g.pdop if g.pdop > 0 else "DOP  --"]
        for i, r in enumerate(rows):
            label(img, r, 14, (220, 232, 255), "TL", 206, 40 + i * 20)
    elif page == S.ABOUT:
        label(img, "Pip - Cartoon Explorer", 20, WHITE, "TL", 12, 6)
        keys = ["Firmware", "Board", "Chip", "Display", "IMU", "GPS", "Camera", "UTC", "Uptime", "Memory", "Render"]
        vals = ["v1.0.0  (Dec 13 2026)", "Waveshare ESP32-S3-LCD-2", "ESP32-S3 v0.2, 2 cores",
                "ST7789 320x240, LVGL 9.6.0", "QMI8658 ok, calibrated", "UBX 10 Hz, 3D fix", "OV5640 ready", "08:30:12",
                "0d 01:23:45", "73k free, 68k lowest", "32 fps, 15 ms/frame"]
        for i in range(11):
            label(img, keys[i], 12, (159, 176, 216), "TL", 12, 34 + i * 16)
            label(img, vals[i], 12, WHITE, "TL", 76, 34 + i * 16)
        label(img, "Hold button: calibrate motion axes", 12, (255, 201, 60), "TL", 12, 214)
    elif page == S.CAL:
        t = ["Lay me flat on a table,\nscreen facing up", "Now stand me upright,\nlike a picture frame", "Got it! Thank you!",
             "That didn't work.\nTry again from About."][c.cal_step]
        f = font(20)
        d = ImageDraw.Draw(img)
        for i, ln in enumerate(t.split("\n")):
            w = d.textlength(ln, font=f)
            d.text(((320 - w) / 2, 10 + i * 24), ln, font=f, fill=WHITE)
        label(img, "Press button to skip", 12, (216, 255, 248), "BR", -10, -8)


def frame(name, page, c, iris=None):
    S.render(page, c)
    S.page_dots(page)
    if iris is not None:
        g2.iris(160, 120, iris, 0x0B1437)
    img = Image.fromarray(g2.snapshot(), "RGB").convert("RGBA")
    if iris is None:
        overlay(img, page, c)
    img = img.convert("RGB").resize((640, 480), Image.NEAREST)
    img.save(os.path.join(OUT, name + ".png"))
    return img


def sim(pip, seconds, fn, t0=[0.0]):
    n = int(seconds * 30)
    for _ in range(n):
        pip.update(1 / 30.0, fn(_ / 30.0))


def sheet(name, imgs):
    cols = 2
    rows = (len(imgs) + 1) // 2
    s = Image.new("RGB", (cols * 640 + (cols - 1) * 8, rows * 480 + (rows - 1) * 8), (40, 40, 40))
    for i, im in enumerate(imgs):
        s.paste(im, ((i % cols) * 648, (i // cols) * 488))
    s.save(os.path.join(OUT, name + ".png"))


def main():
    which = sys.argv[1] if len(sys.argv) > 1 else "all"
    search = Gps()
    imgs = []

    if which in ("all", "home1"):
        # 1 idle
        pip = P.Pip()
        sim(pip, 5.0, lambda t: P.In())
        imgs.append(frame("home_idle", S.HOME, Ctx(pip, Imu(), search, t=5.0)))
        # 2 tilt right-side-down 28 deg
        pip = P.Pip()
        sim(pip, 2.0, lambda t: P.In(lean_deg=28, still_s=0.0))
        imgs.append(frame("home_tilt", S.HOME, Ctx(pip, Imu(lean_deg=28, still_s=0), search, t=2.0)))
        # 3 wobbly, tilted the other way
        pip = P.Pip()
        sim(pip, 2.0, lambda t: P.In(lean_deg=-42, still_s=0.0))
        imgs.append(frame("home_wobbly", S.HOME, Ctx(pip, Imu(lean_deg=-42, still_s=0), search, t=2.2)))
        # 4 surprised by a shake
        pip = P.Pip()
        sim(pip, 3.0, lambda t: P.In())
        sim(pip, 0.05, lambda t: P.In(jolt_g=1.4, still_s=0))
        sim(pip, 0.22, lambda t: P.In(still_s=0))
        imgs.append(frame("home_surprised", S.HOME, Ctx(pip, Imu(still_s=0), search, t=3.3)))
        sheet("sheet_home1", imgs)
    imgs = []
    if which in ("all", "home2"):
        pip = P.Pip()
        sim(pip, 2.0, lambda t: P.In(gyro_dps=420, still_s=0))
        imgs.append(frame("home_dizzy", S.HOME, Ctx(pip, Imu(gyro_dps=420, still_s=0), search, t=2.0)))
        pip = P.Pip()
        g = fix_gps()
        sim(pip, 3.0, lambda t: P.In())
        sim(pip, 0.04, lambda t: P.In(fix_event=True, gps_state=P.GPS_FIX_3D, walk=0.6))
        sim(pip, 0.5, lambda t: P.In(gps_state=P.GPS_FIX_3D, walk=0.6))
        imgs.append(frame("home_excited", S.HOME, Ctx(pip, Imu(), g, t=3.5)))
        pip = P.Pip()
        sim(pip, 56.0, lambda t: P.In(still_s=10 + t))
        imgs.append(frame("home_sleepy", S.HOME, Ctx(pip, Imu(), search, t=56.0)))
        pip = P.Pip()
        S.St.day = 0.0
        g = fix_gps(hour=20, min=0, speed_mps=0.0, course_valid=False)
        sim(pip, 4.0, lambda t: P.In(gps_state=P.GPS_FIX_3D, pitch_deg=0))
        imgs.append(frame("home_night", S.HOME, Ctx(pip, Imu(), g, t=4.0)))
        S.St.day = 1.0
        sheet("sheet_home2", imgs)
    imgs = []
    if which in ("all", "pages"):
        pip = P.Pip()
        g = fix_gps()
        sim(pip, 4.0, lambda t: P.In(gps_state=P.GPS_FIX_3D, walk=0.65))
        trail = [(i * 6.0 + 20 * math.sin(i * 0.35), i * 3.0 + 25 * math.sin(i * 0.2)) for i in range(60)]
        imgs.append(frame("explorer", S.EXPLORER, Ctx(pip, Imu(), g, t=4.0, trail=trail)))
        pip2 = P.Pip()
        sim(pip2, 4.0, lambda t: P.In())
        imgs.append(frame("explorer_nofix", S.EXPLORER, Ctx(pip2, Imu(), search, t=4.0)))
        # IMU world: device rolled, tipped back a little
        th = -24.0
        up = [math.sin(th * S.DEG) * 0.97, math.cos(th * S.DEG) * 0.97, 0.22]
        im = Imu(lean_deg=24.0, theta_deg=th, up=up, planar=0.97, still_s=0.0, pitch_deg=13)
        pip3 = P.Pip()
        sim(pip3, 1.0, lambda t: P.In(lean_deg=0, pitch_deg=0))
        sim(pip3, 1.0, lambda t: P.In(lean_deg=24, pitch_deg=13, still_s=0))
        S.St.sth, S.St.soff = th, 150 * 0.22 / 0.97
        imgs.append(frame("imu_world", S.IMU, Ctx(pip3, im, search, t=3.0)))
        sats = [Sat(0, 44, 62, 30, True), Sat(0, 38, 35, 110, True), Sat(0, 31, 18, 200, True), Sat(0, 46, 75, 280, True),
                Sat(2, 40, 50, 150, True), Sat(2, 28, 12, 330, False), Sat(2, 36, 40, 250, True), Sat(3, 42, 66, 190, True),
                Sat(3, 22, 8, 60, False), Sat(6, 33, 28, 300, True), Sat(6, 37, 55, 80, True), Sat(6, 18, 5, 170, False),
                Sat(1, 30, 30, 215, False)]
        g = fix_gps(sat_fresh=True, sats=sats, sat_used=9)
        imgs.append(frame("radar", S.RADAR, Ctx(pip, Imu(), g, t=1.2)))
        sheet("sheet_pages1", imgs)
        imgs = []
        imgs.append(frame("radar_search", S.RADAR, Ctx(pip, Imu(), search, t=0.7)))
        pip4 = P.Pip()
        sim(pip4, 3.1, lambda t: P.In(gps_state=P.GPS_FIX_3D))
        imgs.append(frame("about", S.ABOUT, Ctx(pip4, Imu(), fix_gps(), t=3.1)))
        imgs.append(frame("cal0", S.CAL, Ctx(pip4, Imu(), search, t=1.0, cal_step=0, cal_prog=0.35)))
        imgs.append(frame("cal1", S.CAL, Ctx(pip4, Imu(), search, t=1.0, cal_step=1, cal_prog=0.8)))
        sheet("sheet_pages2", imgs)
    imgs = []
    if which in ("all", "misc"):
        pip = P.Pip()
        sim(pip, 3.0, lambda t: P.In())
        imgs.append(frame("iris", S.HOME, Ctx(pip, Imu(), search, t=3.0), iris=90))
        pip = P.Pip()
        sim(pip, 2.0, lambda t: P.In(pitch_deg=0))
        sim(pip, 0.6, lambda t: P.In(pitch_deg=-20, lean_deg=-12, still_s=0))
        imgs.append(frame("home_lookdown", S.HOME, Ctx(pip, Imu(lean_deg=-12, still_s=0), Gps(state=P.GPS_NO_DATA, num_sv=0), t=2.6)))
        pip = P.Pip()
        sim(pip, 3.0, lambda t: P.In())
        sim(pip, 0.04, lambda t: P.In(fix_event=True, gps_state=P.GPS_FIX_3D))
        sim(pip, 0.9, lambda t: P.In(gps_state=P.GPS_FIX_3D))
        imgs.append(frame("home_excited2", S.HOME, Ctx(pip, Imu(), fix_gps(speed_mps=0, course_valid=False), t=3.9)))
        imgs.append(frame("cal2", S.CAL, Ctx(pip, Imu(), search, t=1.0, cal_step=2, cal_prog=0.0)))
        sheet("sheet_misc", imgs)


main()
