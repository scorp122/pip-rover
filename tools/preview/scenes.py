"""Line-by-line mirror of main/scenes.cpp -- design preview only."""
import math
from math import sin, cos, fmod
import g2
from g2 import mix, vgrad, circle, ellipse, rbox, capsule, ring, tri, bezier, halfplane, clip, unclip, glow
from pip import GPS_NO_DATA, GPS_SEARCHING, GPS_FIX_2D, GPS_FIX_3D, GPS_LOST

DEG = 0.01745329252
HOME, EXPLORER, IMU, RADAR, CAMERA, ABOUT, CAL = range(7)


def clampf(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def smooth(a, b, x):
    t = clampf((x - a) / (b - a), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def fmodpos(x, m):
    r = math.fmod(x, m)
    return r + m if r < 0 else r


def wrap180(a):
    while a > 180:
        a -= 360
    while a < -180:
        a += 360
    return a


def hash32(x):
    x &= 0xFFFFFFFF
    x ^= x >> 16
    x = (x * 0x7feb352d) & 0xFFFFFFFF
    x ^= x >> 15
    x = (x * 0x846ca68b) & 0xFFFFFFFF
    x ^= x >> 16
    return x


def cloud(x, y, s, c, a):
    rbox(x, y + 6 * s, 26 * s, 8 * s, 8 * s, 0, c, c, a)
    circle(x - 10 * s, y, 10 * s, c, a)
    circle(x + 4 * s, y - 5 * s, 13 * s, c, a)
    circle(x + 17 * s, y + 1 * s, 9 * s, c, a)


class St:  # persistent "static" state of the C++ scenes
    day = 1.0
    scroll = 0.0
    shown = 0.0
    ever = False
    sth = 0.0
    soff = 0.0


def home(c):
    g, imu, pip = c.gps, c.imu, c.pip
    target = 1.0
    if g.time_valid and g.has_last:
        h = fmodpos(g.hour + g.min / 60.0 + g.lon / 15.0, 24.0)
        target = smooth(5.5, 7.5, h) * (1.0 - smooth(18.0, 20.0, h))
    St.day += (target - St.day) * min(1.0, c.dt * 0.6)
    day = St.day
    twilight = 1.0 - abs(2.0 * day - 1.0)
    if g.pos_valid:
        St.scroll += min(g.speed_mps, 30.0) * c.dt * 6.0
    scroll = St.scroll
    lean = imu.lean_deg if imu.ok else 0.0
    px = clampf(lean * 0.25, -10, 10)
    py = clampf(pip.pitch_rel * 0.15, -8, 8)
    vgrad(0, 198, mix(0x0B1437, 0x3FA9F5, day), mix(mix(0x3B2A6B, 0xBDEBFF, day), 0xFF9E6B, twilight * 0.6))
    if day < 0.6:
        na = 1.0 - day / 0.6
        for i in range(26):
            h = hash32(i + 77)
            tw = 0.55 + 0.45 * sin(c.t * (1.5 + (h & 7) * 0.3) + i)
            circle((h >> 8) % 320 + px * 0.3, (h >> 18) % 150 + py * 0.3, 0.9 + (h & 3) * 0.25, 0xFFFFFF, int(255 * na * tw))
    sx, sy = 258 + px * 0.5, 52 + py * 0.5
    if day > 0.5:
        glow(sx, sy, 50, 0xFFF1B0, 150)
        circle(sx, sy, 16, 0xFFD54A)
        glow(sx - 4, sy - 5, 9, 0xFFF3B8, 170)
    else:
        glow(sx, sy, 44, 0xBFD0FF, 100)
        circle(sx, sy, 14, 0xF4F1DE)
        circle(sx - 4, sy - 3, 3.2, 0xD8D4BC)
        circle(sx + 5, sy + 4, 2.2, 0xD8D4BC)
        circle(sx + 3, sy - 6, 1.6, 0xD8D4BC)
    cc = mix(0x8FA0D8, 0xFFFFFF, day)
    cb = [(30, 40, 1.0), (150, 76, 0.7), (262, 26, 0.6)]
    for i in range(3):
        x = fmodpos(cb[i][0] + c.t * 5.0 * cb[i][2] - scroll * 0.15, 420.0) - 50.0
        cloud(x + px * 0.6, cb[i][1] + py * 0.6, cb[i][2], cc, 255)
    clip(0, 0, 319, 197)
    far0, far1 = mix(0x1C2A5E, 0x9BDCC0, day), mix(0x162150, 0x74C3A0, day)
    for i in range(4):
        x = fmodpos(i * 135.0 - scroll * 0.25, 540.0) - 110.0
        ellipse(x + px * 0.8, 200, 105, 44 + (i & 1) * 16, 0, far0, far1)
    near0, near1 = mix(0x152250, 0x6CCB96, day), mix(0x101A40, 0x4FAE77, day)
    for i in range(4):
        x = fmodpos(i * 150.0 + 60.0 - scroll * 0.5, 600.0) - 140.0
        ellipse(x + px, 212, 100, 32 + (i & 1) * 10, 0, near0, near1)
    unclip()
    vgrad(198, 240, mix(0x12204A, 0x58B880, day), mix(0x0C1838, 0x3A9265, day))
    ellipse(160, 224, 150, 13, 0, mix(0x33437A, 0xF4E3AE, day), mix(0x2A3868, 0xE4CC8C, day))
    for i in range(7):
        x = fmodpos(i * 60.0 + 20.0 - scroll, 420.0) - 50.0
        y = 206.0 + float((i * 37) % 30)
        if i % 3 == 0:
            w = sin(c.t * 2.0 + i) * 1.5
            capsule(x, y, x + w, y - 9, 1.0, mix(0x1E3A5A, 0x2F8F5B, day))
            circle(x + w, y - 10, 3.6, mix(0x6A5ACD, 0xFF8FA0, day) if (i & 1) else mix(0x8A7A3A, 0xFFD54A, day))
            circle(x + w, y - 10, 1.5, 0xFFF9EC)
        else:
            gcol = mix(0x1E3A5A, 0x7EDB8F, day)
            w = sin(c.t * 1.7 + i) * 1.2
            capsule(x, y, x - 4 + w, y - 7, 1.1, gcol)
            capsule(x, y, x + w, y - 9, 1.1, gcol)
            capsule(x, y, x + 4 + w, y - 7, 1.1, gcol)
    if day > 0.5:
        bx = 62 + 40 * sin(c.t * 0.5) + 18 * sin(c.t * 1.3)
        by = 128 + 24 * sin(c.t * 0.8)
        f = 1.0 + 3.0 * abs(sin(c.t * 11.0))
        ellipse(bx - 4, by, 5, f, -28, 0xFF8FA0, 0xFF6B5E)
        ellipse(bx + 4, by, 5, f, 28, 0xFF8FA0, 0xFF6B5E)
        capsule(bx, by - 3, bx, by + 3, 1.0, 0x2B3A67)
    else:
        for i in range(4):
            fx = 50 + i * 70 + 20 * sin(c.t * 0.6 + i * 2.1)
            fy = 150 + 22 * sin(c.t * 0.9 + i)
            a = int(150 * (0.5 + 0.5 * sin(c.t * 3.0 + i * 1.7)))
            glow(fx, fy, 9, 0xE8FF8A, a + 40)
            circle(fx, fy, 1.3, 0xFAFFD0, a + 60)
    pip.draw(160, 214, 0.9, 0, True, False, True)
    if pip.speech:
        circle(236, 101, 2.6, 0xFFFFFF, 235)
        circle(245, 93, 4.2, 0xFFFFFF, 235)


def explorer(c):
    g = c.gps
    vgrad(0, 240, 0xFCEFCF, 0xF1D7A0)
    tri(96, 128, 110, 104, 124, 128, 0xE6CB92)
    tri(112, 128, 128, 98, 146, 128, 0xDDBF82)
    tri(124, 106, 128, 98, 133, 106, 0xFFF9EC)
    for i in range(9):
        x, y = 12 + i * 15.0, 136 + sin(i * 0.8) * 5.0
        capsule(x, y, x + 7, y + sin(i * 0.8 + 0.4) * 1.5, 1.2, 0xD9B978)
    cx, cy, R = 228, 84, 50
    circle(cx + 2, cy + 5, R + 9, 0x000000, 22)
    circle(cx + 2, cy + 5, R + 6.5, 0x000000, 30)
    circle(cx, cy, R + 5, 0x2B3A67)
    circle(cx, cy, R, 0xFFF9EC)
    ring(cx, cy, R - 4, 1.4, 0xE6D6BC)
    for i in range(16):
        if i % 4 == 0:
            continue
        a = i * 22.5 * DEG
        r0 = R - 9 if (i & 1) else R - 12
        r1 = R - 6
        capsule(cx + sin(a) * r0, cy - cos(a) * r0, cx + sin(a) * r1, cy - cos(a) * r1, 1.0, 0xB9A27A)
    live = g.course_valid
    if live:
        if not St.ever:
            St.shown, St.ever = g.course_deg, True
        St.shown += wrap180(g.course_deg - St.shown) * min(1.0, c.dt * 5.0)
    if St.ever:
        a = (St.shown + (0.0 if live else sin(c.t * 1.6) * 5.0)) * DEG
        dx, dy = sin(a), -cos(a)
        tri(cx + dx * 27, cy + dy * 27, cx - dy * 7, cy + dx * 7, cx + dy * 7, cy - dx * 7, 0xFF6B5E if live else 0xC9B9A0)
        tri(cx - dx * 22, cy - dy * 22, cx - dy * 7, cy + dx * 7, cx + dy * 7, cy - dx * 7, 0x2B3A67 if live else 0xD9CCB4)
    circle(cx, cy, 5.5, 0x2B3A67)
    circle(cx, cy, 2.2, 0xFFF9EC)
    rbox(230, 195, 82, 35, 13, 0, 0xD9B978, 0xC9A66B)
    rbox(230, 195, 80, 33, 12, 0, 0xFFF9EC, 0xF8EBCB)
    tr = c.trail
    n = len(tr)
    if n >= 2:
        e0, e1 = min(p[0] for p in tr), max(p[0] for p in tr)
        n0, n1 = min(p[1] for p in tr), max(p[1] for p in tr)
        we, wn = max(e1 - e0, 20.0), max(n1 - n0, 20.0)
        s = min(140.0 / we, 34.0 / wn)
        me, mn = (e0 + e1) * 0.5, (n0 + n1) * 0.5
        clip(152, 163, 308, 208)
        pxp = pyp = 0
        for i in range(n):
            x, y = 230 + (tr[i][0] - me) * s, 186 - (tr[i][1] - mn) * s
            if i:
                capsule(pxp, pyp, x, y, 1.6, 0xFF6B5E)
            else:
                circle(x, y, 3.2, 0x2B3A67)
            pxp, pyp = x, y
        pr = 0.5 + 0.5 * sin(c.t * 4.0)
        circle(pxp, pyp, 5.0 + 3.0 * pr, 0xFF6B5E, int(110 * (1.0 - pr)), 3)
        circle(pxp, pyp, 3.4, 0xFF6B5E)
        circle(pxp, pyp, 1.4, 0xFFFFFF)
        unclip()
    c.pip.draw(56, 231, 0.5, 0, False, False, True)


def imu_world(c):
    imu = c.imu
    th_t = off_t = lean = 0.0
    if imu.ok:
        th_t = imu.theta_deg
        off_t = clampf(150.0 * imu.up[2] / max(imu.planar, 0.12), -150, 150)
        lean = imu.lean_deg
    St.sth += wrap180(th_t - St.sth) * min(1.0, c.dt * 14.0)
    St.sth = wrap180(St.sth)
    St.soff += (off_t - St.soff) * min(1.0, c.dt * 10.0)
    sth, soff = St.sth, St.soff
    ux, uy = sin(sth * DEG), -cos(sth * DEG)
    rx, ry = -uy, ux
    hx, hy = 160 + ux * soff, 126 + uy * soff
    vgrad(0, 240, 0x58BFFF, 0xDDF5FF)
    glow(hx + ux * 92 + rx * 96, hy + uy * 92 + ry * 96, 46, 0xFFF1B0, 150)
    circle(hx + ux * 92 + rx * 96, hy + uy * 92 + ry * 96, 14, 0xFFD54A)
    cloud(hx + ux * 70 - rx * 100, hy + uy * 70 - ry * 100, 0.8, 0xFFFFFF, 255)
    cloud(hx + ux * 120 + rx * 10 + 20 * sin(c.t * 0.2), hy + uy * 120 + ry * 10, 0.55, 0xFFFFFF, 255)
    halfplane(hx, hy, ux, uy, 0x6FD394)
    halfplane(hx - ux * 26, hy - uy * 26, ux, uy, 0x57BE7F)
    halfplane(hx - ux * 74, hy - uy * 74, ux, uy, 0x43A66B)
    capsule(hx - rx * 420, hy - ry * 420, hx + rx * 420, hy + ry * 420, 1.3, 0xFFFFFF, 150)
    ix, iy = 160, 160
    ellipse(ix - ux * 10, iy - uy * 10, 54, 17, sth, 0x9A7352, 0x74533A)
    ellipse(ix, iy, 62, 11, sth, 0x8FE3A0, 0x5BC47A)
    c.pip.draw(ix + ux * 3, iy + uy * 3, 0.62, sth, False, False, False)
    rbox(160, 221, 72, 9, 9, 0, 0x14204A, 0x14204A, 150)
    capsule(150, 214, 150, 228, 0.8, 0xFFFFFF, 120)
    capsule(170, 214, 170, 228, 0.8, 0xFFFFFF, 120)
    bxp = 160 - clampf(lean / 45.0, -1, 1) * 60.0
    circle(bxp, 221, 7, 0x8CFFB0 if abs(lean) < 2.0 else 0xFFD54A)
    circle(bxp - 2, 219, 2, 0xFFFFFF, 200)
    rbox(306, 120, 8, 62, 8, 0, 0x14204A, 0x14204A, 150)
    capsule(299, 112, 313, 112, 0.8, 0xFFFFFF, 120)
    capsule(299, 128, 313, 128, 0.8, 0xFFFFFF, 120)
    pr = c.pip.pitch_rel if imu.ok else 0.0
    byp = 120 - clampf(pr / 45.0, -1, 1) * 52.0
    circle(306, byp, 6, 0x8CFFB0 if abs(pr) < 2.0 else 0xFFD54A)
    circle(304, byp - 2, 1.8, 0xFFFFFF, 200)


def gnss_colour(gn):
    return {0: 0x5BE0A0, 2: 0x6FB7FF, 3: 0xFFD166, 6: 0xFF8FA0}.get(gn, 0xC8A2FF)


def radar(c):
    g = c.gps
    alive = g.state != GPS_NO_DATA
    fix = g.pos_valid
    cx, cy, R = 104, 122, 86
    vgrad(0, 240, 0x0B1437, 0x15214F)
    for i in range(14):
        h = hash32(i + 5)
        circle((h >> 8) % 320, (h >> 18) % 240, 0.9, 0xFFFFFF, int(120 + 100 * sin(c.t * 1.3 + i)))
    circle(cx, cy, R + 4, 0x0D1A44)
    ring(cx, cy, R, 2.5, 0x4DA3FF, 255 if alive else 90)
    ring(cx, cy, R * 2 / 3, 1.2, 0x2E86FF, 150 if alive else 60)
    ring(cx, cy, R / 3, 1.2, 0x2E86FF, 150 if alive else 60)
    capsule(cx - R, cy, cx + R, cy, 0.6, 0x4DA3FF, 70)
    capsule(cx, cy - R, cx, cy + R, 0.6, 0x4DA3FF, 70)
    sweep = math.fmod(c.t * (60.0 if fix else 140.0), 360.0)
    if alive:
        clip(int(cx - R), int(cy - R), int(cx + R), int(cy + R))
        for i in range(9):
            a0 = (sweep - i * 6.0) * DEG
            a1 = (sweep - (i + 1) * 6.0 - 0.4) * DEG
            tri(cx, cy, cx + sin(a0) * R, cy - cos(a0) * R, cx + sin(a1) * R, cy - cos(a1) * R, 0x4DE8FF, 95 - i * 10)
        unclip()
    if g.sat_fresh:
        for s in g.sats:
            if s.elev < 0 or s.elev > 90:
                continue
            r = R * (90 - s.elev) / 90.0
            a = s.azim * DEG
            x, y = cx + sin(a) * r, cy - cos(a) * r
            lag = fmodpos(sweep - s.azim, 360.0)
            ping = 1.0 - lag / 90.0 if lag < 90.0 else 0.0
            sz = 2.0 + s.cno / 14.0
            col = gnss_colour(s.gnss)
            if s.used:
                glow(x, y, sz + 7 + 3 * ping, col, int(110 + 130 * ping))
                circle(x, y, sz, col)
                circle(x, y, sz * 0.4, 0xFFFFFF, 220)
            else:
                circle(x, y, sz * 0.8, col, int(90 + 80 * ping))
    if g.course_valid:
        a = g.course_deg * DEG
        dx, dy = sin(a), -cos(a)
        bx, by = cx + dx * (R - 4), cy + dy * (R - 4)
        tri(cx + dx * (R + 9), cy + dy * (R + 9), bx - dy * 6, by + dx * 6, bx + dy * 6, by - dx * 6, 0xFF6B5E)
    me = 0x3DDBB4 if fix else (0xFFC93C if g.state == GPS_SEARCHING else (0xFF8A3C if g.state == GPS_LOST else 0xFF5A5A))
    if alive:
        p = math.fmod(c.t * (0.8 if fix else 1.6), 1.0)
        ring(cx, cy, 4 + p * 18, 1.6, me, int(220 * (1.0 - p)))
    circle(cx, cy, 4.5, me)
    circle(cx, cy, 1.8, 0xFFFFFF)
    capsule(206, 227, 311, 227, 0.7, 0x4DA3FF, 120)
    if g.sat_fresh:
        for i, s in enumerate(g.sats[:14]):
            h = clampf(s.cno / 50.0, 0.04, 1.0) * 40.0
            rbox(209.0 + i * 7.5, 226 - h * 0.5, 2.6, h * 0.5, 2.0, 0, gnss_colour(s.gnss), gnss_colour(s.gnss),
                 255 if s.used else 100)


def about(c):
    vgrad(0, 240, 0x2B3A67, 0x18223F)
    circle(276, 56, 78, 0x3DDBB4, 16)
    circle(276, 56, 50, 0x3DDBB4, 16)
    circle(30, 226, 62, 0xFF6B5E, 18)
    c.pip.draw(266, 231, 0.5, 0, False, True, True)


def calibrate(c):
    vgrad(0, 240, 0x22ADA5, 0x127B86)
    cx, cy = 160, 138
    ring(cx, cy, 70, 6, 0xFFFFFF, 50)
    for i in range(int(c.cal_prog * 48.0)):
        a = i * 7.5 * DEG
        circle(cx + sin(a) * 70, cy - cos(a) * 70, 3.0, 0xFFFFFF)
    if c.cal_step == 0:
        ellipse(cx, cy + 22, 58, 9, 0, 0, 0, 50)
        rbox(cx, cy + 10, 52, 9, 5, 0, 0x2B3A67, 0x1B2A49)
        rbox(cx, cy + 5, 46, 3.5, 3, 0, 0x8FE9FF, 0x4DC3F0)
        b = sin(c.t * 4.0) * 3.0
        capsule(cx, cy - 8 + b, cx, cy - 30 + b, 2.6, 0xFFD54A)
        tri(cx, cy - 42 + b, cx - 9, cy - 28 + b, cx + 9, cy - 28 + b, 0xFFD54A)
    elif c.cal_step == 1:
        ellipse(cx, cy + 40, 50, 6, 0, 0, 0, 50)
        rbox(cx, cy, 50, 38, 8, 0, 0x2B3A67, 0x1B2A49)
        rbox(cx, cy, 43, 31, 5, 0, 0x8FE9FF, 0x4DC3F0)
        circle(cx - 13, cy - 5, 4, 0x1B2A49)
        circle(cx + 13, cy - 5, 4, 0x1B2A49)
        bezier(cx - 10, cy + 8, cx, cy + 18, cx + 10, cy + 8, 2.0, 0x1B2A49)
    elif c.cal_step == 2:
        capsule(cx - 26, cy + 2, cx - 8, cy + 20, 6, 0xFFFFFF)
        capsule(cx - 8, cy + 20, cx + 28, cy - 20, 6, 0xFFFFFF)
    else:
        capsule(cx - 20, cy - 20, cx + 20, cy + 20, 6, 0xFFD0C8)
        capsule(cx + 20, cy - 20, cx - 20, cy + 20, 6, 0xFFD0C8)
    c.pip.draw(44, 234, 0.42, 0, False, c.cal_step == 2, True)


def eye(c):
    # the real screen shows the live camera picture; this is its "no camera" look
    vgrad(0, 240, 0x1B2A49, 0x0B1437)
    circle(160, 112, 46, 0x26386A)
    ring(160, 112, 46, 3, 0xFF7A7A)
    bezier(132, 112, 160, 132 + 4 * sin(c.t * 2.0), 188, 112, 2.6, 0xFFFFFF)
    c.pip.draw(266, 231, 0.5, 0, False, False, True)


def render(page, c):
    [home, explorer, imu_world, radar, eye, about, calibrate][page](c)


def page_dots(page):
    n = 6
    if page >= n:
        return
    step, x0 = 12.0, 160.0 - (n - 1) * 12.0 * 0.5
    rbox(160, 235.5, n * step * 0.5 + 4.0, 4.5, 4.5, 0, 0x0B1437, 0x0B1437, 95)
    for i in range(n):
        x = x0 + i * step
        if i == page:
            capsule(x - 3.5, 235.5, x + 3.5, 235.5, 2.4, 0xFFFFFF)
        else:
            circle(x, 235.5, 1.9, 0xFFFFFF, 130)
