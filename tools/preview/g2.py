"""numpy mirror of main/gfx2d.cpp -- design preview only (not shipped)."""
import math
import numpy as np

W, H = 320, 240
fb = np.zeros((H, W, 3), np.float32)
_clip = [0, 0, W - 1, H - 1]
DEG = 0.01745329252


def rgbv(c):
    return np.array([(c >> 16) & 255, (c >> 8) & 255, c & 255], np.float32)


def mix(a, b, t):
    if t <= 0:
        return a
    if t >= 1:
        return b
    v = rgbv(a) + (rgbv(b) - rgbv(a)) * t
    return (int(v[0]) << 16) | (int(v[1]) << 8) | int(v[2])


def clip(x0, y0, x1, y1):
    _clip[:] = [max(0, int(x0)), max(0, int(y0)), min(W - 1, int(x1)), min(H - 1, int(y1))]


def unclip():
    _clip[:] = [0, 0, W - 1, H - 1]


def vgrad(y0, y1, top, bottom):
    y0 = max(y0, _clip[1])
    y1 = min(y1, _clip[3] + 1)
    if y1 <= y0:
        return
    t = ((np.arange(y0, y1) - y0) / float(y1 - y0))[:, None, None]
    col = rgbv(top) + (rgbv(bottom) - rgbv(top)) * t
    # emulate the 2x2 ordered dither into RGB565
    yy, xx = np.meshgrid(np.arange(y0, y1), np.arange(W), indexing="ij")
    bias = np.where((xx + yy) & 1, 0.75, 0.25)[..., None]
    scale = np.array([31 / 255.0, 63 / 255.0, 31 / 255.0], np.float32)
    q = np.floor(col * scale + bias)
    fb[y0:y1, :, :] = q / np.array([31, 63, 31], np.float32) * 255.0


def rect(x, y, w, h, c, alpha=255):
    x0, y0 = max(x, _clip[0]), max(y, _clip[1])
    x1, y1 = min(x + w - 1, _clip[2]), min(y + h - 1, _clip[3])
    if x1 < x0 or y1 < y0:
        return
    r = fb[y0:y1 + 1, x0:x1 + 1]
    r += (rgbv(c) - r) * (alpha / 255.0)


def _shade(bx0, by0, bx1, by1, sdf, c0, c1, alpha, feather):
    if alpha <= 0:
        return
    half = feather * 0.5
    x0 = max(_clip[0], int(math.floor(bx0 - half)))
    x1 = min(_clip[2], int(math.ceil(bx1 + half)))
    y0 = max(_clip[1], int(math.floor(by0 - half)))
    y1 = min(_clip[3], int(math.ceil(by1 + half)))
    if x1 < x0 or y1 < y0:
        return
    xs = np.arange(x0, x1 + 1) + 0.5
    ys = np.arange(y0, y1 + 1) + 0.5
    X, Y = np.meshgrid(xs, ys)
    d = sdf(X, Y)
    cov = np.clip((half - d) / feather, 0, 1) * (min(alpha, 255) / 255.0)
    t = np.clip((ys - by0) / (by1 - by0 + 0.001), 0, 1)[:, None, None]
    col = rgbv(c0) + (rgbv(c1) - rgbv(c0)) * t
    r = fb[y0:y1 + 1, x0:x1 + 1]
    r += (col - r) * cov[..., None]


def circle(cx, cy, r, c, alpha=255, feather=1.0):
    if r <= 0:
        return
    _shade(cx - r, cy - r, cx + r, cy + r, lambda X, Y: np.hypot(X - cx, Y - cy) - r, c, c, alpha, feather)


def ellipse(cx, cy, rx, ry, rot, c0, c1, alpha=255, feather=1.0):
    if rx < 0.3 or ry < 0.3:
        return
    cs, sn = math.cos(rot * DEG), math.sin(rot * DEG)
    ex = abs(rx * cs) + abs(ry * sn)
    ey = abs(rx * sn) + abs(ry * cs)

    def sdf(X, Y):
        dx, dy = X - cx, Y - cy
        lx, ly = dx * cs + dy * sn, -dx * sn + dy * cs
        k1 = np.hypot(lx / rx, ly / ry)
        k2 = np.hypot(lx / (rx * rx), ly / (ry * ry))
        return np.where(k2 > 1e-6, k1 * (k1 - 1.0) / np.maximum(k2, 1e-6), -min(rx, ry))

    _shade(cx - ex, cy - ey, cx + ex, cy + ey, sdf, c0, c1, alpha, feather)


def rbox(cx, cy, hw, hh, rad, rot, c0, c1, alpha=255, feather=1.0):
    if hw <= 0 or hh <= 0:
        return
    rad = min(rad, hw, hh)
    cs, sn = math.cos(rot * DEG), math.sin(rot * DEG)
    ex = abs(hw * cs) + abs(hh * sn)
    ey = abs(hw * sn) + abs(hh * cs)
    iw, ih = hw - rad, hh - rad

    def sdf(X, Y):
        dx, dy = X - cx, Y - cy
        qx = np.abs(dx * cs + dy * sn) - iw
        qy = np.abs(-dx * sn + dy * cs) - ih
        return np.hypot(np.maximum(qx, 0), np.maximum(qy, 0)) + np.minimum(np.maximum(qx, qy), 0) - rad

    _shade(cx - ex, cy - ey, cx + ex, cy + ey, sdf, c0, c1, alpha, feather)


def glow(cx, cy, r, c, alpha):
    if r <= 0.5 or alpha <= 0:
        return
    x0, x1 = max(_clip[0], int(math.floor(cx - r))), min(_clip[2], int(math.ceil(cx + r)))
    y0, y1 = max(_clip[1], int(math.floor(cy - r))), min(_clip[3], int(math.ceil(cy + r)))
    if x1 < x0 or y1 < y0:
        return
    X, Y = np.meshgrid(np.arange(x0, x1 + 1) + 0.5, np.arange(y0, y1 + 1) + 0.5)
    t = np.clip(1.0 - ((X - cx) ** 2 + (Y - cy) ** 2) / (r * r), 0, 1)
    cov = t * t * (min(alpha, 255) / 255.0)
    reg = fb[y0:y1 + 1, x0:x1 + 1]
    reg += (rgbv(c) - reg) * cov[..., None]


def capsule(x0, y0, x1, y1, r, c, alpha=255):
    bx, by = x1 - x0, y1 - y0
    l2 = bx * bx + by * by
    il = 1.0 / l2 if l2 > 1e-6 else 0.0

    def sdf(X, Y):
        px, py = X - x0, Y - y0
        h = np.clip((px * bx + py * by) * il, 0, 1)
        return np.hypot(px - bx * h, py - by * h) - r

    _shade(min(x0, x1) - r, min(y0, y1) - r, max(x0, x1) + r, max(y0, y1) + r, sdf, c, c, alpha, 1.0)


def ring(cx, cy, r, thick, c, alpha=255):
    ht = thick * 0.5
    ro = r + ht
    _shade(cx - ro, cy - ro, cx + ro, cy + ro, lambda X, Y: np.abs(np.hypot(X - cx, Y - cy) - r) - ht, c, c, alpha, 1.0)


def tri(x0, y0, x1, y1, x2, y2, c, alpha=255):
    area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0)
    if abs(area) < 0.01:
        return
    if area < 0:
        x1, x2 = x2, x1
        y1, y2 = y2, y1
    px = [x0, x1, x2, x0]
    py = [y0, y1, y2, y0]
    ns = []
    for i in range(3):
        ex, ey = px[i + 1] - px[i], py[i + 1] - py[i]
        l = math.hypot(ex, ey)
        if l < 1e-4:
            return
        ns.append((ey / l, -ex / l, px[i], py[i]))

    def sdf(X, Y):
        d = None
        for nx, ny, ox, oy in ns:
            v = (X - ox) * nx + (Y - oy) * ny
            d = v if d is None else np.maximum(d, v)
        return d

    _shade(min(x0, x1, x2), min(y0, y1, y2), max(x0, x1, x2), max(y0, y1, y2), sdf, c, c, alpha, 1.0)


def bezier(x0, y0, cx, cy, x1, y1, r, c):
    N = 7
    px, py = x0, y0
    for i in range(1, N + 1):
        t = i / N
        u = 1 - t
        x = u * u * x0 + 2 * u * t * cx + t * t * x1
        y = u * u * y0 + 2 * u * t * cy + t * t * y1
        capsule(px, py, x, y, r, c)
        px, py = x, y


def halfplane(px, py, nx, ny, c, alpha=255):
    _shade(0, 0, W, H, lambda X, Y: (X - px) * nx + (Y - py) * ny, c, c, alpha, 1.0)


def iris(cx, cy, r, c):
    _shade(0, 0, W, H, lambda X, Y: r - np.hypot(X - cx, Y - cy), c, c, 255, 1.5)


def snapshot():
    """Return the frame as RGB565-quantised uint8."""
    q = np.clip(fb, 0, 255)
    out = np.empty_like(q)
    out[..., 0] = np.floor(q[..., 0] / 8) * 8 * 255 / 248
    out[..., 1] = np.floor(q[..., 1] / 4) * 4 * 255 / 252
    out[..., 2] = np.floor(q[..., 2] / 8) * 8 * 255 / 248
    return out.astype(np.uint8)
