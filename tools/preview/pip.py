"""Line-by-line mirror of main/pip.cpp -- design preview only."""
import math
import random
from math import sin, cos, floor
import g2

DEG = 0.01745329252
PI = 3.14159265
IDLE, HAPPY, EXCITED, SURPRISED, DIZZY, SLEEPY, WOBBLY = range(7)
GPS_NO_DATA, GPS_SEARCHING, GPS_FIX_2D, GPS_FIX_3D, GPS_LOST = range(5)

C_WHITE, C_CREAM, C_CREAM_D, C_CORAL = 0xFFFFFF, 0xFFF9EC, 0xE6D6BC, 0xFF6B5E
C_CORAL_D, C_ORANGE, C_ORANGE_D, C_ARM = 0xD94F45, 0xFFB23E, 0xF08A24, 0xEE8E2A
C_NAVY, C_NAVY_D, C_LEG, C_TEAL = 0x26386A, 0x141E3C, 0x2B3A67, 0x19C3B1
C_PUPIL, C_PINK, C_YELLOW, C_METAL = 0x0E1630, 0xFF8FA0, 0xFFD54A, 0x8A94A6

_rng = random.Random(7)


def clampf(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def wrap180(a):
    while a > 180:
        a -= 360
    while a < -180:
        a += 360
    return a


class Spring:
    def __init__(self):
        self.x = 0.0
        self.v = 0.0

    def step(self, target, k, d, dt):
        self.v += ((target - self.x) * k - self.v * d) * dt
        self.x += self.v * dt


class In:
    def __init__(self, **kw):
        self.imu_ok = True
        self.lean_deg = 0.0
        self.pitch_deg = 0.0
        self.gyro_dps = 0.0
        self.jolt_g = 0.0
        self.still_s = 5.0
        self.walk = 0.0
        self.gps_state = GPS_SEARCHING
        self.fix_event = False
        self.lost_event = False
        self.__dict__.update(kw)


class Xf:
    def __init__(self, ox, oy, deg, k):
        self.ox, self.oy, self.deg, self.k = ox, oy, deg, k
        self.c, self.s = cos(deg * DEG), sin(deg * DEG)

    def pt(self, x, y):
        return (self.ox + self.k * (x * self.c - y * self.s), self.oy + self.k * (x * self.s + y * self.c))

    def child(self, px, py, rot):
        X, Y = self.pt(px, py)
        return Xf(X, Y, self.deg + rot, self.k)


def xcircle(T, x, y, r, c, a=255, f=1.0):
    X, Y = T.pt(x, y)
    g2.circle(X, Y, r * T.k, c, a, f)


def xglow(T, x, y, r, c, a):
    X, Y = T.pt(x, y)
    g2.glow(X, Y, r * T.k, c, a)


def xrbox(T, x, y, hw, hh, rad, c0, c1, a=255):
    X, Y = T.pt(x, y)
    g2.rbox(X, Y, hw * T.k, hh * T.k, rad * T.k, T.deg, c0, c1, a)


def xell(T, x, y, rx, ry, rot, c0, c1, a=255, f=1.0):
    X, Y = T.pt(x, y)
    g2.ellipse(X, Y, rx * T.k, ry * T.k, T.deg + rot, c0, c1, a, f)


def xcap(T, x0, y0, x1, y1, r, c, a=255):
    X0, Y0 = T.pt(x0, y0)
    X1, Y1 = T.pt(x1, y1)
    g2.capsule(X0, Y0, X1, Y1, max(0.6, r * T.k), c, a)


def xbez(T, x0, y0, cx, cy, x1, y1, r, c):
    X0, Y0 = T.pt(x0, y0)
    CX, CY = T.pt(cx, cy)
    X1, Y1 = T.pt(x1, y1)
    g2.bezier(X0, Y0, CX, CY, X1, Y1, max(0.7, r * T.k), c)


def xstar(T, x, y, size, c, a=255):
    xcap(T, x - size, y, x + size, y, size * 0.28, c, a)
    xcap(T, x, y - size, x, y + size, size * 0.28, c, a)
    xcircle(T, x, y, size * 0.45, c, a)


def beacon_colour(st):
    return {GPS_FIX_3D: 0x3DDBB4, GPS_FIX_2D: 0x9BE15D, GPS_SEARCHING: 0xFFC93C, GPS_LOST: 0xFF8A3C}.get(st, 0xFF5A5A)


class Pip:
    def __init__(self):
        self.mood = IDLE
        self.speech = None
        self.pitch_rel = 0.0
        self.slide = Spring()
        self.t = self.mood_t = self.speech_t = 0.0
        self.pitch0 = 0.0
        self.pitch0_init = False
        self.dizzy_acc = self.shake_cool = self.idle_t = 0.0
        self.nag_t = 12.0
        self.blink_t, self.blink_ph = 2.0, 0.0
        self.gaze_t, self.gaze_x, self.gaze_y = 3.0, 0.0, 0.0
        self.breath = self.walk_amt = self.walk_ph = self.hop_t = 0.0
        self.jump_y = self.jump_v = self.sway = 0.0
        self.gps_state = 0
        self.lean, self.head_tilt, self.look_x, self.look_y = Spring(), Spring(), Spring(), Spring()
        self.arm_l, self.arm_r, self.squash, self.ant = Spring(), Spring(), Spring(), Spring()
        self.eye_open, self.smile = Spring(), Spring()

    def set_mood(self, m, s):
        self.mood, self.mood_t = m, s

    def say(self, text, s):
        self.speech, self.speech_t = text, s

    def update(self, dt, i):
        s = self
        s.t += dt
        s.gps_state = i.gps_state
        lean_in = i.lean_deg if i.imu_ok else 0.0
        if i.imu_ok:
            if not s.pitch0_init:
                s.pitch0, s.pitch0_init = i.pitch_deg, True
            dp = wrap180(i.pitch_deg - s.pitch0)
            if i.still_s > 0.5:
                s.pitch0 = wrap180(s.pitch0 + dp * min(1.0, dt / 6.0))
            s.pitch_rel = wrap180(i.pitch_deg - s.pitch0)
        else:
            s.pitch_rel = 0
        if s.mood_t > 0:
            s.mood_t -= dt
        if s.shake_cool > 0:
            s.shake_cool -= dt
        if s.speech_t > 0:
            s.speech_t -= dt
            if s.speech_t <= 0:
                s.speech = None
        if i.imu_ok:
            if i.gyro_dps > 230:
                s.dizzy_acc += dt
            else:
                s.dizzy_acc = max(0.0, s.dizzy_acc - dt * 0.8)
            if s.dizzy_acc > 1.0:
                if s.mood != DIZZY:
                    s.say("So dizzy...", 3.0)
                s.set_mood(DIZZY, 3.2)
                s.dizzy_acc = 0.6
            elif i.jolt_g > 0.8 and s.mood != DIZZY and s.shake_cool <= 0:
                s.set_mood(SURPRISED, 1.3)
                s.say("Whoa!", 1.4)
                if s.jump_y >= 0:
                    s.jump_v = -190.0
                s.shake_cool = 0.7
        if i.fix_event:
            s.set_mood(EXCITED, 3.2)
            s.say("GPS fix! Let's explore!", 3.6)
        if i.lost_event:
            s.set_mood(SURPRISED, 1.2)
            s.say("Uh-oh, I lost the sky...", 3.2)
        moving = (not i.imu_ok) or i.still_s < 0.3 or i.walk > 0.05
        s.idle_t = 0.0 if moving else s.idle_t + dt
        if s.mood == SLEEPY and i.imu_ok and i.still_s < 0.1 and i.gyro_dps > 12:
            s.set_mood(SURPRISED, 0.8)
            s.say("Oh! Hi again!", 2.0)
        elif s.mood == IDLE and i.imu_ok and s.idle_t > 50:
            s.set_mood(SLEEPY, 1e9)
            s.say("zzz...", 3.0)
        if s.mood == IDLE and abs(lean_in) > 33:
            s.set_mood(WOBBLY, 1e9)
        if s.mood == WOBBLY and abs(lean_in) < 25:
            s.set_mood(IDLE, 0)
        if s.mood_t <= 0 and s.mood != IDLE:
            if s.mood == EXCITED:
                s.set_mood(HAPPY, 2.5)
            else:
                s.set_mood(IDLE, 0)
        if s.mood == IDLE and not s.speech:
            s.nag_t -= dt
            if s.nag_t <= 0:
                s.nag_t = 24 + _rng.random() * 14
                if not i.imu_ok:
                    s.say("I can't feel any motion!", 3.0)
                elif i.gps_state == GPS_NO_DATA:
                    s.say("I can't hear my GPS...", 3.0)
                elif i.gps_state == GPS_SEARCHING:
                    s.say("Looking for satellites...", 3.0)

        lean_t = clampf(lean_in * 0.55, -24, 24)
        slide_t = clampf(lean_in * 1.3, -38, 38)
        head_t = -lean_t * 0.5 + sin(s.t * 0.7) * 2.0
        lx_t = clampf(lean_in / 18.0, -1, 1)
        ly_t = clampf(-s.pitch_rel / 22.0, -1, 1)
        tilt = clampf(abs(lean_in) / 30.0, 0, 1)
        al_t = 0.28 + tilt * (1.5 if lean_in > 0 else 0.5)
        ar_t = 0.28 + tilt * (0.5 if lean_in > 0 else 1.5)
        eye_t, smile_t = 1.0, 0.55
        s.sway = 0
        s.gaze_t -= dt
        if s.gaze_t <= 0:
            if s.gaze_x != 0 or s.gaze_y != 0:
                s.gaze_x = s.gaze_y = 0
                s.gaze_t = 2.0 + _rng.random() * 3.0
            else:
                s.gaze_x = _rng.random() * 2 - 1
                s.gaze_y = _rng.random() * 1.1 - 0.6
                s.gaze_t = 0.7 + _rng.random() * 1.2
        if s.idle_t > 2.5 and s.mood == IDLE:
            lx_t += s.gaze_x
            ly_t += s.gaze_y
        m = s.mood
        if m == HAPPY:
            smile_t = 1.0
        elif m == EXCITED:
            smile_t = 1.0
            al_t = 1.95 + sin(s.t * 14) * 0.3
            ar_t = 1.95 - sin(s.t * 14) * 0.3
            s.hop_t -= dt
            if s.jump_y >= 0 and s.hop_t <= 0:
                s.jump_v = -235.0
                s.hop_t = 0.15
        elif m == SURPRISED:
            eye_t = 1.15
            al_t = ar_t = 2.0
        elif m == DIZZY:
            s.sway = sin(s.t * 4.2) * 9.0
            head_t = sin(s.t * 5.0 + 1.0) * 12.0
            al_t = 1.0 + sin(s.t * 6.0) * 0.5
            ar_t = 1.0 - sin(s.t * 6.0) * 0.5
        elif m == SLEEPY:
            eye_t, smile_t = 0.2, 0.2
            head_t = 9.0 + sin(s.t * 1.1) * 3.0
            al_t = ar_t = 0.12
            lx_t, ly_t = 0, 0.5
        elif m == WOBBLY:
            smile_t, eye_t = -0.6, 1.08
        s.blink_t -= dt
        if s.blink_t <= 0:
            s.blink_ph = 0.16
            s.blink_t = 0.3 if _rng.random() < 0.2 else 2.0 + _rng.random() * 4.0
        if s.blink_ph > 0:
            s.blink_ph -= dt
        s.lean.step(lean_t, 90, 11, dt)
        s.slide.step(slide_t, 60, 10, dt)
        s.head_tilt.step(head_t, 110, 12, dt)
        s.look_x.step(clampf(lx_t, -1.2, 1.2), 160, 20, dt)
        s.look_y.step(clampf(ly_t, -1.2, 1.2), 160, 20, dt)
        s.arm_l.step(al_t, 140, 13, dt)
        s.arm_r.step(ar_t, 140, 13, dt)
        s.eye_open.step(eye_t, 260, 26, dt)
        s.smile.step(smile_t, 120, 16, dt)
        s.squash.step(0.0, 320, 16, dt)
        s.ant.step(clampf(s.lean.x * 0.5 - s.slide.v * 0.12 - s.lean.v * 0.15 + s.sway * 1.5, -50, 50), 70, 4.5, dt)
        if s.jump_y < 0 or s.jump_v < 0:
            s.jump_v += 900.0 * dt
            s.jump_y += s.jump_v * dt
            if s.jump_y >= 0:
                s.jump_y = 0
                s.jump_v = 0
                s.squash.v += 10.0
        s.breath += dt * (1.2 if s.mood == SLEEPY else 2.3)
        s.walk_amt += (clampf(i.walk, 0, 1) - s.walk_amt) * min(1.0, dt * 4.0)
        s.walk_ph += dt * (5.0 + 7.0 * s.walk_amt)

    def draw(self, x, y, scale, rot_deg, use_lean, wave, shadow):
        s = self
        k = scale
        t = s.t
        gx = x + (s.slide.x * k if use_lean else 0.0)
        gy = y
        root = Xf(gx, gy, rot_deg, k)
        if shadow:
            sh = 1.0 - clampf(-s.jump_y / 70.0, 0, 0.55)
            X, Y = root.pt(0, 3)
            g2.ellipse(X, Y, 48 * k * sh, 7.5 * k * sh, root.deg, 0, 0, 38)
            g2.ellipse(X, Y, 37 * k * sh, 5.0 * k * sh, root.deg, 0, 0, 44)
        B = root.child(0, s.jump_y, (s.lean.x if use_lean else 0.0) + s.sway)
        br = sin(s.breath)
        sy = 1.0 + 0.025 * br - 0.22 * s.squash.x
        sx = 1.0 - 0.012 * br + 0.16 * s.squash.x
        bob = s.walk_amt * abs(sin(s.walk_ph)) * 3.0
        by = -48.0 * sy - bob
        beacon = beacon_colour(s.gps_state)
        pulse = 0.5 + 0.5 * sin(t * (7.0 if s.gps_state == GPS_SEARCHING else 2.5))
        J = root.child(0, s.jump_y, 0.0)
        for side in (-1, 1):
            lift = s.walk_amt * max(0.0, sin(s.walk_ph + (0.0 if side > 0 else PI))) * 8.0
            hx, hy = B.pt(side * 13.0, by + 20.0)
            fx, fy = J.pt(side * 15.0, -9.0 - lift)
            g2.capsule(hx, hy, fx, fy, 6.0 * k, C_LEG)
            xrbox(J, side * 17.0, -6.5 - lift, 12.0, 6.5, 6.0, C_CORAL, C_CORAL_D)
        for side in (-1, 1):
            ang = s.arm_l.x if side < 0 else s.arm_r.x
            ang += s.walk_amt * sin(s.walk_ph + (PI if side > 0 else 0.0)) * 0.45
            if wave and side > 0:
                ang = 1.9 + 0.35 * sin(t * 7.0)
            ax, ay = side * 32.0 * sx, by - 13.0
            hx, hy = ax + side * sin(ang) * 30.0, ay + cos(ang) * 30.0
            xcap(B, ax, ay, hx, hy, 6.5, C_ARM)
            xcircle(B, hx, hy, 8.0, C_CREAM)
        xrbox(B, 0, by, 33.0 * sx, 27.0 * sy, 20.0, C_ORANGE, C_ORANGE_D)
        xrbox(B, 0, by + 4.0, 15.0, 10.0, 5.0, C_CREAM, C_CREAM_D)
        xglow(B, 0, by + 4.0, 12.5, beacon, int(90 + 110 * pulse))
        xcircle(B, 0, by + 4.0, 4.5, beacon)
        ny = by - 27.0 * sy + 4.0
        sa = 0.5 + s.ant.x * 0.02
        xcap(B, 15.0, ny + 2.0, 15.0 + sin(sa) * 17.0, ny + 2.0 + cos(sa) * 17.0, 4.5, C_CORAL_D)
        xrbox(B, 0, ny, 23.0, 6.5, 6.5, C_CORAL, C_CORAL_D)
        Hd = B.child(0, ny - 2.0 - 1.5 * sin(s.breath - 0.7), s.head_tilt.x)
        ar = s.ant.x * DEG
        tx, ty = sin(ar) * 26.0, -84.0 - cos(ar) * 26.0
        xcap(Hd, 0, -84.0, tx, ty, 2.2, C_METAL)
        xglow(Hd, tx, ty, 19.0, beacon, int(80 + 120 * pulse))
        xcircle(Hd, tx, ty, 6.5, beacon)
        xcircle(Hd, tx - 2.0, ty - 2.0, 2.0, C_WHITE, 170)
        for side in (-1, 1):
            xcircle(Hd, side * 61.0, -42.0, 12.0, C_CORAL)
            xcircle(Hd, side * 64.0, -42.0, 6.0, 0xFFD0C8)
        xrbox(Hd, 0, -44.0, 60.0, 44.0, 34.0, C_CREAM, C_CREAM_D)
        xell(Hd, -20.0, -79.0, 24.0, 5.0, -6.0, C_WHITE, C_WHITE, 130, 3.0)
        xrbox(Hd, 0, -40.0, 49.0, 31.0, 24.0, C_NAVY, C_NAVY_D)
        xcap(Hd, -39.0, -56.0, -31.0, -63.0, 2.0, C_WHITE, 55)
        lx, ly = s.look_x.x, s.look_y.x
        blink = 1.0
        if s.blink_ph > 0:
            blink = abs(s.blink_ph - 0.08) / 0.08
        open_ = clampf(s.eye_open.x * blink, 0.08, 1.25)
        ey = -42.0 + ly * 2.0
        m = s.mood
        for side in (-1, 1):
            cx = side * 21.0 + lx * 3.0
            if m == EXCITED:
                xbez(Hd, cx - 11.0, ey + 5.0, cx, ey - 13.0, cx + 11.0, ey + 5.0, 2.6, C_WHITE)
            elif m == DIZZY:
                px, py = cx, ey
                for i in range(1, 13):
                    a = t * 7.0 * side + i * 0.85
                    r = 1.0 + i * 1.0
                    qx, qy = cx + cos(a) * r, ey + sin(a) * r
                    xcap(Hd, px, py, qx, qy, 1.5, C_WHITE)
                    px, py = qx, qy
            else:
                R = 14.0 * (1.1 if m == SURPRISED else 1.0)
                ry = max(1.7, R * min(open_, 1.0))
                xell(Hd, cx, ey, R, ry, 0, C_WHITE, 0xDCEBFF)
                if open_ > 0.45:
                    ir = min(7.0 if m == SURPRISED else 9.5, ry - 1.5)
                    px, py = cx + lx * 4.2, ey + ly * 3.5
                    xcircle(Hd, px, py, ir, C_TEAL)
                    xcircle(Hd, px, py, ir * 0.58, C_PUPIL)
                    xcircle(Hd, px - ir * 0.32, py - ir * 0.36, ir * 0.27, C_WHITE)
                    xcircle(Hd, px + ir * 0.3, py + ir * 0.32, ir * 0.13, C_WHITE, 200)
            xell(Hd, side * 37.0, -24.0, 7.0, 4.0, 0, C_PINK, C_PINK, 150, 2.5)
        mx, my = lx * 2.0, -21.0
        if m == SURPRISED:
            xell(Hd, mx, my + 1.0, 5.0, 6.5, 0, 0xFF7A6B, C_CORAL_D)
        elif m == DIZZY:
            px, py = mx - 10.0, my
            for i in range(1, 6):
                qx, qy = mx - 10.0 + i * 4.0, my + sin(i * 1.7 + t * 9.0) * 2.4
                xcap(Hd, px, py, qx, qy, 1.6, C_WHITE)
                px, py = qx, qy
        elif m == EXCITED:
            xrbox(Hd, mx, my + 2.0, 9.0, 5.5, 5.0, 0xFF7A6B, C_CORAL_D)
            xcap(Hd, mx - 7.0, my - 2.5, mx + 7.0, my - 2.5, 1.7, C_WHITE)
        elif m == SLEEPY:
            xcircle(Hd, mx, my + 1.0, 2.8 + 0.6 * br, C_CORAL)
        else:
            sm = s.smile.x
            xbez(Hd, mx - 9.0, my - sm * 2.0, mx, my + sm * 9.0, mx + 9.0, my - sm * 2.0, 1.8, C_WHITE)
        if m == DIZZY:
            for i in range(3):
                a = t * 3.2 + i * 2.094
                xstar(Hd, cos(a) * 42.0, -100.0 + sin(a) * 9.0, 5.0, C_YELLOW)
        elif m == EXCITED:
            for i in range(6):
                a = t * 0.8 + i * 1.047
                r = 84.0 + 8.0 * sin(t * 6.0 + i)
                xstar(B, cos(a) * r, by - 62.0 + sin(a) * r * 0.8, 3.5 + 2.0 * sin(t * 9.0 + i * 2.0),
                      C_YELLOW if (i & 1) else C_WHITE)
        elif m == SLEEPY:
            for i in range(3):
                p = t * 0.3 + i * 0.333
                p -= floor(p)
                zx, zy, z = 50.0 + p * 26.0, -86.0 - p * 44.0, 3.0 + p * 4.0
                a = int(255 * (1.0 - p))
                xcap(Hd, zx - z, zy - z, zx + z, zy - z, 1.3, C_WHITE, a)
                xcap(Hd, zx + z, zy - z, zx - z, zy + z, 1.3, C_WHITE, a)
                xcap(Hd, zx - z, zy + z, zx + z, zy + z, 1.3, C_WHITE, a)
        elif m == SURPRISED:
            xcap(Hd, 66.0, -102.0, 62.0, -88.0, 2.8, C_YELLOW)
            xcircle(Hd, 60.0, -80.0, 3.0, C_YELLOW)
        elif m == WOBBLY:
            p = t * 1.3
            p -= floor(p)
            xcircle(Hd, 60.0, -74.0 + p * 14.0, 3.6, 0x8FD8FF, int(255 * (1.0 - p)))
