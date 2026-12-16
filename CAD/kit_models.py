#!/usr/bin/env python3
"""NAFSAN DOG R1 - detailed, true-colour 3D models of the bought electronic parts.

These are for pictures only (the electronics kit photo and the animation). The fit tests in
check_fit.py use the simple boxes in dog_generator.py. Sizes follow the real parts:
Arduino Nano V3, Nano I/O expansion shield, MG90S / SG90 servos, HC-05 (ZS-040), HC-SR04,
TT gear motor, 2 x 18650 holder, MP1584EN buck, KCD1 rocker, passive buzzer, S8050, 1N4007,
resistors, Dupont jumper wires, M3 screws and nuts.

Every function returns a list of photo_render items in the part's own frame.
"""
import math

import numpy as np
from manifold3d import Manifold

import dog_generator as g
from photo_render import prepare, tris_of, xf_item

box, cyl_z, cyl_x, cyl_y, union, extrude = g.box, g.cyl_z, g.cyl_x, g.cyl_y, g.union, g.extrude

# colours
PCB_BLUE = (14, 82, 170)
PCB_BLUE2 = (24, 104, 196)
PCB_GREEN = (22, 112, 66)
SILK = (236, 238, 240)
BLACK = (22, 22, 24)
DARKGREY = (52, 52, 56)
SILVER = (196, 199, 204)
TIN = (210, 212, 214)
GOLD = (222, 176, 70)
BRASS = (205, 168, 92)
COPPER = (196, 118, 66)
WIRE_BROWN, WIRE_RED, WIRE_ORANGE = (104, 62, 36), (205, 32, 30), (244, 140, 24)
WIRE_BLACK = (34, 34, 36)
SG90_BLUE = (38, 104, 214)
MG90S_BLACK = (34, 34, 37)
TT_YELLOW = (250, 196, 28)
CREAM = (238, 233, 218)
CELL_BLUE = (36, 78, 172)
HORN_WHITE = (246, 246, 242)


def I(m, col, mat="plastic", smooth=True, crease=38.0):
    if m is None:
        return None
    if isinstance(m, Manifold) and m.is_empty():
        return None
    return prepare(m, col, mat, smooth, crease)


def clean(items):
    return [it for it in items if it is not None]


def place(items, T, offset=None):
    return [xf_item(it, T, offset) for it in items]


def T_of(yaw=0.0, x=0.0, y=0.0, z=0.0, R=None):
    Rz = g.rot_z(yaw)
    if R is not None:
        Rz = Rz @ R
    return Rz, np.array([x, y, z], float)


def rot_x(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


# ---------------------------------------------------------------- helpers
def text_top(s, h, x, y, z, t=0.04, font="arialbd.ttf", rot=0.0, tracking=0.05):
    """Flat text on a top face (reads along +x, letters up = +y)."""
    try:
        return extrude(g._text_cs(s, h, font, x, y, rot, tracking), z, z + t)
    except (FileNotFoundError, ValueError, KeyError, TypeError):
        return None


def text_front(s, h, x, z, yface, t=0.04, font="arialbd.ttf", tracking=0.05):
    """Text on a face that looks towards -y (reads along +x, letters up = +z)."""
    try:
        cs = g._text_cs(s, h, font, x, z, 0.0, tracking)
    except (FileNotFoundError, ValueError, KeyError, TypeError):
        return None
    m = cs.extrude(t)                                         # (u, v, w)
    return m.transform(np.array([[1, 0, 0, 0], [0, 0, -1, yface], [0, 1, 0, 0.0]]))


def spline(ctrl, n=8):
    P = np.asarray(ctrl, float)
    P = np.vstack([2 * P[0] - P[1], P, 2 * P[-1] - P[-2]])
    out = []
    for i in range(1, len(P) - 2):
        p0, p1, p2, p3 = P[i - 1:i + 3]
        for t in np.linspace(0, 1, n, endpoint=False):
            out.append(0.5 * (2 * p1 + (-p0 + p2) * t + (2 * p0 - 5 * p1 + 4 * p2 - p3) * t * t +
                              (-p0 + 3 * p1 - 3 * p2 + p3) * t ** 3))
    out.append(P[-2])
    return np.array(out)


def tube(path, r, seg=10):
    sph = [Manifold.sphere(r, seg).translate(tuple(float(c) for c in p)) for p in path]
    return np.concatenate([tris_of(Manifold.batch_hull([a, b])) for a, b in zip(sph, sph[1:])])


def lateral(path):
    tan = np.gradient(path, axis=0)
    tan /= np.maximum(np.linalg.norm(tan, axis=1), 1e-9)[:, None]
    lat = np.cross([0, 0, 1.0], tan)
    ln = np.linalg.norm(lat, axis=1)
    lat[ln < 1e-6] = [0, 1.0, 0]
    lat /= np.maximum(np.linalg.norm(lat, axis=1), 1e-9)[:, None]
    return tan, lat


def ribbon(path, r, colours, mat="plastic", spacing=None):
    """Flat multi-core cable (cores side by side) along a path."""
    _, lat = lateral(path)
    sp = spacing or 2 * r + 0.05
    n = len(colours)
    out = []
    for k, c in enumerate(colours):
        off = (k - (n - 1) / 2) * sp
        out.append(prepare(tube(path + lat * off, r), c, mat, True, 50))
    return out


def dupont(path, pins, female=True):
    """Black Dupont housing on the end of a wire path (pins side by side across the path)."""
    tan, lat = lateral(path)
    t, l = tan[-1], lat[-1]
    w = pins * 2.54
    m = box(0, 14.0, -w / 2, w / 2, -1.27, 1.27)
    if female:
        for k in range(pins):
            yy = (k - (pins - 1) / 2) * 2.54
            m = m - box(13.6, 14.2, yy - 0.5, yy + 0.5, -0.5, 0.5)
    yaw = math.degrees(math.atan2(t[1], t[0]))
    T = (g.rot_z(yaw), path[-1] - t * 0.5)
    out = [xf_item(I(m, BLACK, "plastic"), T)]
    if not female:
        pinm = union([box(14.0, 20.0, (k - (pins - 1) / 2) * 2.54 - 0.32, (k - (pins - 1) / 2) * 2.54 + 0.32,
                          -0.32, 0.32) for k in range(pins)])
        out.append(xf_item(I(pinm, GOLD, "gold"), T))
    return out


def pin_row(n, pitch, x0, y, z0, z1, axis="x", w=0.64):
    """n square header pins along x (or y)."""
    ps = []
    for k in range(n):
        c = x0 + k * pitch
        if axis == "x":
            ps.append(box(c - w / 2, c + w / 2, y - w / 2, y + w / 2, z0, z1))
        else:
            ps.append(box(y - w / 2, y + w / 2, c - w / 2, c + w / 2, z0, z1))
    return union(ps)


def solder_dots(pts, z, r=0.75):
    return union([cyl_z(x, y, z, z + 0.45, r, 16) + cyl_z(x, y, z + 0.45, z + 0.8, r * 0.55, 12) for x, y in pts])


def pcb(x0, x1, y0, y1, z0, t=1.6, r=0.8, holes=()):
    m = extrude(g.rrect(x0, x1, y0, y1, r), z0, z0 + t)
    for hx, hy, hr in holes:
        m = m - cyl_z(hx, hy, z0 - 1, z0 + t + 1, hr, 24)
    return m


def hole_rings(holes, z, ring=0.9):
    return union([cyl_z(x, y, z, z + 0.04, r + ring, 28) - cyl_z(x, y, z - 1, z + 1, r, 24) for x, y, r in holes])


# ---------------------------------------------------------------- servos
def horn_items(ang=0.0):
    """White single-arm horn with its screw; top face at z = 0 (like dog_generator.horn_model)."""
    horn = g.horn_model(ang)
    a = math.radians(ang)
    for k in range(5):
        rr = 5.6 + k * 2.1
        horn = horn - cyl_z(rr * math.cos(a), rr * math.sin(a), -5, 1, 0.5, 12)
    scr = cyl_z(0, 0, 0, 0.7, 1.15, 24) - box(-1.4, 1.4, -0.18, 0.18, 0.35, 5) - box(-0.18, 0.18, -1.4, 1.4, 0.35, 5)
    return clean([I(horn, HORN_WHITE, "plastic"), I(scr, SILVER, "metal")])


def servo(kind="MG90S", cable=True, horn_ang=0.0, coil=True, horn=True):
    """MG90S (black, metal gears) or SG90 (blue). Servo frame of dog_generator: shaft = +z through
    (0, 0), case bottom at z = 0, case towards -x. The label faces -y."""
    hw = g.SV_W / 2
    mg = kind == "MG90S"
    case_c = MG90S_BLACK if mg else SG90_BLUE
    case_m = "plastic" if mg else "glossy"
    x0, x1 = g.CASE_X0, g.CASE_X1
    it = []
    # case in 3 pieces with seams
    segs = [(0.0, 3.6), (3.85, g.FL_Z), (g.FL_Z + g.FL_T, g.SV_H - 3.4), (g.SV_H - 3.15, g.SV_H)]
    shell = [box(x0, x1, -hw, hw, a, b) for a, b in segs]
    seam = box(x0 + 0.3, x1 - 0.3, -hw + 0.3, hw - 0.3, 0, g.SV_H)
    flange = box(g.FL_X0, g.FL_X1, -hw, hw, g.FL_Z, g.FL_Z + g.FL_T)
    for hx in g.FL_HOLES:
        flange = flange - cyl_z(hx, 0, 0, 30, 1.0, 20)
        sx = hx + (1 if hx > 0 else -1) * 2.5
        flange = flange - box(min(hx, sx), max(hx, sx), -0.45, 0.45, 0, 30)
    dome = cyl_z(0, 0, g.SV_H, g.DOME_TOP, g.DOME_R, 48) + cyl_z(-6.4, 0, g.SV_H, g.SV_H + 1.8, 3.2, 40)
    it += [I(union(shell + [flange, dome]), case_c, case_m), I(seam, (12, 12, 14) if mg else (20, 60, 140), "matte")]
    # bottom screws (visible from below) and the 4 case screws' heads
    it.append(I(union([cyl_z(x, y, -0.3, 0.0, 0.9, 16) for x in (x0 + 2.0, x1 - 2.0) for y in (-hw + 2, hw - 2)]),
                SILVER, "metal"))
    # spline + horn + horn screw
    spl = cyl_z(0, 0, g.DOME_TOP, g.HORN_TOP - g.HORN_HUB_H, g.SPLINE_R, 32)
    it.append(I(spl, BRASS if mg else CREAM, "metal" if mg else "plastic"))
    if horn:
        it += place(horn_items(horn_ang), (np.eye(3), np.array([0, 0, g.HORN_TOP])))
    # label on both long sides
    lz0, lz1 = 4.6, g.FL_Z - 0.8
    for sgn in (-1, 1):
        ya, yb = (hw - 0.01, hw + 0.05) if sgn > 0 else (-hw - 0.05, -hw + 0.01)
        lab = box(x0 + 1.0, x1 - 1.0, ya, yb, lz0, lz1)
        it.append(I(lab, (205, 207, 212) if mg else (236, 240, 246), "metal" if mg else "plastic"))
    cx = (x0 + x1) / 2
    tc = (20, 20, 22) if mg else (22, 60, 150)
    it.append(I(text_front(kind, 3.4, cx, (lz0 + lz1) / 2 + 1.5, -hw - 0.05, font="ariblk.ttf"), tc, "matte", False))
    it.append(I(text_front("METAL GEAR" if mg else "MICRO SERVO 9g", 1.3, cx, lz0 + 1.6, -hw - 0.05), tc, "matte",
                False))
    # cable grommet + 3 cores
    it.append(I(box(x0 - 1.2, x0, -2.4, 2.4, 0.7, 3.6), case_c, case_m))
    if cable:
        r = 0.55
        ex = x0 - 1.0
        if coil:
            ctrl = [(ex, 0, 2.2), (ex - 3, 0, 1.6), (ex - 7, 0.5, r + 0.05), (ex - 12, 3.5, r),
                    (ex - 15.5, 9.5, r), (ex - 13, 15.5, r), (ex - 6.5, 17.5, r), (ex - 1.5, 15, r + 1.25),
                    (ex - 1.0, 9, r + 1.25), (ex - 4, 3.8, 2.4), (ex - 10, 0.6, 2.6)]
            path = spline(ctrl, 7)
            it += ribbon(path, r, [WIRE_BROWN, WIRE_RED, WIRE_ORANGE])
            plug = box(0, 14, -3.8, 3.8, -1.27, 1.27)
            ang = math.degrees(math.atan2(-0.55, -0.85))
            it.append(xf_item(I(plug, BLACK), (g.rot_z(ang), np.array([ex - 10.5, 0.2, 2.6]))))
        else:
            path = np.array([(ex, 0, 2.2), (ex - 5, 0, 2.2)])
            it += ribbon(path, r, [WIRE_BROWN, WIRE_RED, WIRE_ORANGE])
    return clean(it)


# ---------------------------------------------------------------- Arduino Nano
NANO_L, NANO_W = 43.2, 18.5


def nano(pins_down=True):
    """Arduino Nano V3 clone, USB towards -x. Board underside at z = 0 if pins_down is False, else the
    header pins stand on z = 0 (board underside at z = 8.5)."""
    zb = 8.5 if pins_down else 0.0
    zt = zb + 1.6
    L, Wd = NANO_L, NANO_W
    xs = [-17.78 + 2.54 * k for k in range(15)]
    holes = [(x, y, 0.5) for x in xs for y in (-7.62, 7.62)]
    it = [I(pcb(-L / 2, L / 2, -Wd / 2, Wd / 2, zb, 1.6, 0.6, holes), PCB_BLUE, "pcb", True, 30)]
    it.append(I(hole_rings(holes, zt, 0.42), TIN, "metal"))
    it.append(I(solder_dots([(x, y) for x, y, _ in holes], zt, 0.62), TIN, "metal"))
    if pins_down:
        it.append(I(union([box(-19.05, 19.05, y - 1.27, y + 1.27, zb - 2.5, zb) for y in (-7.62, 7.62)]), BLACK))
        it.append(I(union([pin_row(15, 2.54, -17.78, y, 0.0, zb, "x") for y in (-7.62, 7.62)]), GOLD, "gold"))
    # ATmega328P TQFP-32, 45 deg
    chip = box(-3.5, 3.5, -3.5, 3.5, zt, zt + 1.0)
    legs = box(-4.4, 4.4, -4.4, 4.4, zt, zt + 0.25) - box(-3.2, 3.2, -3.2, 3.2, zt - 1, zt + 1)
    for m, c, mt in ((chip, BLACK, "plastic"), (legs, TIN, "metal")):
        it.append(I(m.rotate((0, 0, 45)).translate((7.0, 0, 0)), c, mt))
    it.append(I(cyl_z(5.0, -2.0, zt + 1.0, zt + 1.03, 0.4, 12).rotate((0, 0, 0)), (60, 60, 62), "matte"))
    # mini USB
    usb = box(-L / 2 - 1.2, -L / 2 + 7.8, -3.85, 3.85, zt, zt + 3.9)
    usb = usb - box(-L / 2 - 2, -L / 2 - 0.4, -3.2, 3.2, zt + 0.5, zt + 3.3)
    it.append(I(usb, SILVER, "metal", False))
    it.append(I(box(-L / 2 - 0.6, -L / 2 + 1.0, -2.2, 2.2, zt + 1.4, zt + 2.4), BLACK, "plastic"))
    # CH340 (on top on most clones), regulator, reset button, LEDs, crystal, small parts
    it.append(I(box(-13.5, -7.5, -6.2, -2.2, zt, zt + 1.5), BLACK))
    it.append(I(box(-13.5, -7.5, -6.6, -6.2, zt, zt + 0.3) + box(-13.5, -7.5, -2.2, -1.8, zt, zt + 0.3), TIN, "metal"))
    it.append(I(box(-11.5, -8.0, 2.4, 6.8, zt, zt + 1.6), BLACK))
    it.append(I(box(-11.2, -8.3, 6.8, 7.4, zt, zt + 0.3), TIN, "metal"))
    it.append(I(box(-3.0, 3.0, 4.0, 7.2, zt, zt + 1.3), TIN, "metal"))
    it.append(I(cyl_z(0, 5.6, zt + 1.3, zt + 2.0, 0.9, 20), BLACK))
    it.append(I(union([box(1.0 + 2.4 * k, 2.6 + 2.4 * k, -7.6, -6.8, zt, zt + 0.6) for k in range(4)]),
                (250, 250, 236), "glossy"))
    it.append(I(box(-4.5, -1.5, -1.6, 0.0, zt, zt + 1.0), SILVER, "metal"))
    small = [box(x, x + 1.6, y, y + 0.8, zt, zt + 0.5) for x, y in
             ((-5, -5.5), (-3, 2), (12, 4.5), (12, -5.5), (15, 2), (-15.5, 0), (3, -4.5))]
    it.append(I(union(small[:4]), (190, 160, 110), "plastic"))
    it.append(I(union(small[4:]), BLACK))
    # ICSP pads
    it.append(I(hole_rings([(18.4, dy * 2.54, 0.45) for dy in (-1, 0, 1)] +
                           [(15.86, dy * 2.54, 0.45) for dy in (-1, 0, 1)], zt, 0.4), TIN, "metal"))
    it.append(I(text_top("NANO V3.0", 1.25, 0.5, -3.6, zt), SILK, "matte", False))
    return clean(it)


# ---------------------------------------------------------------- Nano I/O expansion shield
SHIELD_L, SHIELD_W = g.BOARD


def nano_shield(with_nano=True, z0=0.0):
    """Nano I/O shield: female sockets for the Nano, 3-row S-V-G headers (yellow / red / black), DC jack.
    PCB underside at z0, length along x, DC jack and USB towards -x."""
    L, Wd = SHIELD_L, SHIELD_W
    zt = z0 + 1.6
    holes = [(sx * (L / 2 - 3.2), sy * (Wd / 2 - 3.2), 1.6) for sx in (1, -1) for sy in (1, -1)]
    it = [I(pcb(-L / 2, L / 2, -Wd / 2, Wd / 2, z0, 1.6, 1.2, holes), PCB_BLUE, "pcb", True, 30)]
    it.append(I(hole_rings(holes, zt, 1.0), TIN, "metal"))
    xs = [-17.78 + 2.54 * k for k in range(15)]
    # Nano sockets
    sock = union([box(-19.05, 19.05, y - 1.27, y + 1.27, zt, zt + 8.5) for y in (-7.62, 7.62)])
    it.append(I(sock, (40, 40, 44), "plastic"))
    it.append(I(union([box(x - 0.45, x + 0.45, y - 0.45, y + 0.45, zt + 8.5, zt + 8.54) for x in xs
                       for y in (-7.62, 7.62)]), (4, 4, 4), "matte", False))
    # 3-row headers on both sides: S (yellow) next to the socket, then V (red), then G (black)
    cols = [(240, 196, 30), (206, 36, 32), (30, 30, 32)]
    for side in (1, -1):
        for k, c in enumerate(cols):
            y = side * (13.2 + 2.54 * k)
            it.append(I(box(-19.05, 19.05, y - 1.27, y + 1.27, zt, zt + 2.5), c, "plastic"))
            it.append(I(pin_row(15, 2.54, -17.78, y, zt + 2.5, zt + 8.5, "x"), GOLD, "gold"))
        it.append(I(text_top("G", 1.4, 21.2, side * (13.2 + 5.08), zt), SILK, "matte", False))
        it.append(I(text_top("V", 1.4, 21.2, side * (13.2 + 2.54), zt), SILK, "matte", False))
        it.append(I(text_top("S", 1.4, 21.2, side * 13.2, zt), SILK, "matte", False))
    it.append(I(text_top("D2  D3  D4  D5  D6  D7  D8  D9  D10 D11 D12 D13", 1.0, 0, -22.3 + 0.0, zt,
                         tracking=0.0), SILK, "matte", False))
    it.append(I(text_top("A7  A6  A5  A4  A3  A2  A1  A0  AREF  5V  GND", 1.0, 0, 22.3, zt, tracking=0.0), SILK,
                "matte", False))
    # DC jack (towards -x), screw terminal, regulator, caps, LED
    jx0 = -L / 2 - 1.5
    jack = box(jx0, jx0 + 14.0, -4.5, 4.5, zt, zt + 11.0) - cyl_x(0, zt + 6.5, jx0 - 1, jx0 + 9, 3.1, 32)
    it.append(I(jack, BLACK, "plastic"))
    it.append(I(cyl_x(0, zt + 6.5, jx0 + 2.0, jx0 + 9.5, 1.0, 16), SILVER, "metal"))
    term = box(-L / 2 + 0.5, -L / 2 + 8.1, 9.0, 19.0, zt, zt + 10.0)
    it.append(I(term, (30, 120, 220), "plastic"))
    it.append(I(union([cyl_z(-L / 2 + 4.3, y, zt + 10.0, zt + 10.4, 1.6, 20) for y in (11.5, 16.5)]), SILVER, "metal"))
    it.append(I(union([box(-L / 2 + 4.3 - 1.4, -L / 2 + 4.3 + 1.4, y - 0.25, y + 0.25, zt + 10.38, zt + 10.45)
                       for y in (11.5, 16.5)]), (60, 60, 60), "matte"))
    for cx, cy in ((-L / 2 + 4.6, -14.0),):
        it.append(I(box(cx - 3.3, cx + 3.3, cy - 3.3, cy + 3.3, zt, zt + 1.5), BLACK))
        can = cyl_z(cx, cy, zt + 1.5, zt + 6.6, 3.1, 40)
        it.append(I(can, SILVER, "metal"))
        it.append(I(cyl_z(cx, cy, zt + 6.6, zt + 6.64, 3.0, 40) ^ box(cx - 4, cx - 1.2, cy - 4, cy + 4, 0, 20), BLACK,
                    "matte"))
    it.append(I(box(21.0, 27.5, -6.0, 0.0, zt, zt + 1.6), BLACK))
    it.append(I(box(21.6, 26.9, 0.0, 1.3, zt, zt + 0.25), TIN, "metal"))
    it.append(I(box(23.0, 24.6, 4.0, 4.8, zt, zt + 0.6), (230, 40, 30), "glossy"))
    it.append(I(text_top("NANO IO SHIELD", 1.6, 24.5, 10.0, zt, rot=90), SILK, "matte", False))
    it.append(I(text_top("PWR", 1.0, 23.8, 6.0, zt), SILK, "matte", False))
    if with_nano:
        it += place(nano(pins_down=False), T_of(0, 0, 0, zt + 8.5))
    return clean(it)


# ---------------------------------------------------------------- HC-05 (ZS-040)
def hc05():
    """HC-05 on its ZS-040 carrier, lying flat. Right-angle 6-pin header towards -x. PCB underside z = 1.2."""
    z0, zt = 1.2, 2.8
    L, Wd = 37.3, 15.5
    it = [I(pcb(-L / 2, L / 2, -Wd / 2, Wd / 2, z0, 1.6, 0.8), PCB_BLUE, "pcb", True, 30)]
    # module
    mz = zt + 0.8
    it.append(I(box(-10.0, 17.0, -6.5, 6.5, zt, mz), PCB_BLUE2, "pcb"))
    pads = union([box(-9.0 + 1.5 * k, -8.2 + 1.5 * k, s * 6.5 - 0.6, s * 6.5 + 0.6, zt - 0.02, mz + 0.03)
                  for k in range(16) for s in (1, -1)])
    it.append(I(pads, GOLD, "gold", False))
    it.append(I(box(-7.5, -1.0, -3.2, 3.2, mz, mz + 1.0), BLACK))
    it.append(I(box(0.5, 5.5, -2.2, 2.2, mz, mz + 1.2), BLACK))
    it.append(I(box(6.5, 9.0, 1.0, 2.5, mz, mz + 0.8), SILVER, "metal"))
    ant = []
    for k in range(6):                                      # antenna meander
        x = 11.0 + k * 1.0
        ant.append(box(x, x + 0.35, -5.0, 5.0, mz, mz + 0.03))
        y = 5.0 if k % 2 == 0 else -5.0
        ant.append(box(x, x + 1.35, y - 0.35 if y > 0 else y, y if y > 0 else y + 0.35, mz, mz + 0.03))
    it.append(I(union(ant), GOLD, "gold", False))
    # header (right angle, pins sticking out past the -x edge)
    it.append(I(box(-L / 2 - 2.5, -L / 2 + 0.2, -7.62, 7.62, zt, zt + 2.5), BLACK))
    pins = union([box(-L / 2 - 8.5, -L / 2 + 1.5, (k - 2.5) * 2.54 - 0.32, (k - 2.5) * 2.54 + 0.32, zt + 0.93,
                      zt + 1.57) for k in range(6)])
    it.append(I(pins, GOLD, "gold"))
    for k, s in enumerate(["STATE", "RXD", "TXD", "GND", "VCC", "EN"]):
        it.append(I(text_top(s, 0.9, -L / 2 + 4.8, (k - 2.5) * 2.54, zt, tracking=0.02), SILK, "matte", False))
    # button + LED + regulator
    it.append(I(box(-12.0, -11.0 + 2.0, 3.2, 7.0, zt, zt + 1.4), SILVER, "metal"))
    it.append(I(cyl_z(-11.0, 5.1, zt + 1.4, zt + 1.9, 0.8, 16), BLACK))
    it.append(I(box(-12.0, -10.6, -6.6, -5.8, zt, zt + 0.6), (240, 60, 40), "glossy"))
    it.append(I(box(-12.0, -10.0, -4.0, -1.0, zt, zt + 1.1), BLACK))
    it.append(I(text_top("ZS-040", 1.1, -11.0, 0.8, zt, rot=90), SILK, "matte", False))
    return clean(it)


# ---------------------------------------------------------------- HC-SR04
def sr04():
    """HC-SR04 in its own frame: u (x) along the board, v (y) up the board (pins at v < 0), w (z) out of
    the front face (front face at w = 0). Returns items."""
    l, h, t = g.SR04_PCB
    it = [I(pcb(-l / 2, l / 2, 0, h, -t, t, 0.6,
                [(sx * 20.5, vy, 0.9) for sx in (1, -1) for vy in (2.0, 18.0)]), PCB_BLUE, "pcb", True, 30)]
    it.append(I(hole_rings([(sx * 20.5, vy, 0.9) for sx in (1, -1) for vy in (2.0, 18.0)], 0.0, 0.7), TIN, "metal"))
    for sx, lab in ((-1, "T"), (1, "R")):
        u = sx * g.SR04_EYE_DY
        vc = h / 2
        house = cyl_z(u, vc, 0.0, g.SR04_EYE_L - 0.4, g.SR04_EYE_R, 64)
        rim = cyl_z(u, vc, g.SR04_EYE_L - 0.4, g.SR04_EYE_L, g.SR04_EYE_R, 64) - \
            cyl_z(u, vc, g.SR04_EYE_L - 1.0, g.SR04_EYE_L + 1, g.SR04_EYE_R - 1.0, 64)
        it.append(I(house + rim, (206, 209, 214), "metal"))
        it.append(I(cyl_z(u, vc, g.SR04_EYE_L - 0.6, g.SR04_EYE_L - 0.5, g.SR04_EYE_R - 1.0, 64), (28, 28, 30),
                    "matte"))
        mesh = union([box(u - 7, u + 7, vc + k * 1.1 - 0.12, vc + k * 1.1 + 0.12, g.SR04_EYE_L - 0.5,
                          g.SR04_EYE_L - 0.42) for k in range(-6, 7)]) ^ cyl_z(u, vc, 0, 20, g.SR04_EYE_R - 1.0, 64)
        it.append(I(mesh, (70, 70, 74), "metal", False))
        it.append(I(text_top(lab, 2.0, u, 1.3, 0.0), SILK, "matte", False))
    crys = g.extrude(g.hull2(g.circle(-3.0, 16.3, 1.9, 24), g.circle(3.0, 16.3, 1.9, 24)), 0.0, 3.6)
    it.append(I(crys, SILVER, "metal"))
    it.append(I(text_top("HC-SR04", 1.35, 0.0, 10.0, 0.0, tracking=0.02), SILK, "matte", False))
    for k, s in enumerate(["Vcc", "Trig", "Echo", "Gnd"]):
        it.append(I(text_top(s, 0.85, (k - 1.5) * 2.54, 3.3, 0.0, tracking=0.0, rot=0), SILK, "matte", False))
    # pins straight down in the board plane + black spacer
    it.append(I(box(-5.08, 5.08, -2.5, 0.0, -t - 0.6, 0.6), BLACK))
    it.append(I(union([box((k - 1.5) * 2.54 - 0.32, (k - 1.5) * 2.54 + 0.32, -9.0, 1.5, -t / 2 - 0.32, -t / 2 + 0.32)
                       for k in range(4)]), GOLD, "gold"))
    # chips on the back
    it.append(I(union([box(-15, -6, 7, 13, -t - 1.4, -t), box(-3, 5, 7, 13, -t - 1.4, -t), box(8, 16, 7, 13, -t - 1.4, -t)]),
                BLACK))
    return clean(it)


def sr04_head_frame():
    """The HC-SR04 placed like sr04_model() in the dog's head frame."""
    R = np.array([[0, 0, 1.0], [1.0, 0, 0], [0, 1.0, 0]])       # u -> y, v -> z, w -> x
    return place(sr04(), (R, np.array([g.SR04_X, 0.0, g.SR04_Z0])))


# ---------------------------------------------------------------- TT gear motor
def tt_motor(wires=True):
    """Yellow TT gear motor in its shaft frame: shaft along z through (0, 0), gearbox mid-plane z = 0,
    motor can towards +x."""
    off = np.array([-g.X_SHAFT, 0.0, -(g.WALL_H - g.TT_T / 2)])
    parts = dict(g.tt_motor())
    it = [I(parts["gearbox"].translate(tuple(off)), TT_YELLOW, "plastic"),
          I(parts["shaft"].translate(tuple(off)), CREAM, "plastic")]
    can = parts["can"].translate(tuple(off))
    cx0 = g.TT_LEN - g.TT_FRONT - 20
    body = can ^ box(cx0 - 1, cx0 + 18.5, -20, 20, -20, 20)
    cap = can ^ box(cx0 + 18.5, cx0 + 30, -20, 20, -20, 20)
    it.append(I(body, SILVER, "metal"))
    it.append(I(cap ^ box(cx0 + 18.5, cx0 + 20.0, -20, 20, -20, 20), (30, 30, 32), "plastic"))
    it.append(I(cap - box(cx0 + 18.5, cx0 + 20.0, -20, 20, -20, 20), COPPER, "metal"))
    # white clip around the can
    clip = (cyl_x(0, 0, cx0 + 6, cx0 + 10, 10.6, 48) - cyl_x(0, 0, cx0 + 5, cx0 + 11, 10.05, 48)) ^ \
        box(-100, 100, -8.2, 8.2, -100, 100)
    it.append(I(clip, (244, 244, 240), "plastic"))
    seam = box(-g.TT_FRONT + 2, cx0, -g.TT_H / 2 - 0.05, g.TT_H / 2 + 0.05, -0.2, 0.2) - \
        box(-100, 100, -g.TT_H / 2 + 0.25, g.TT_H / 2 - 0.25, -1, 1)
    it.append(I(seam, (180, 140, 20), "matte"))
    if wires:
        for dy, c in ((-4.5, WIRE_RED), (4.5, WIRE_BLACK)):
            p = spline([(cx0 + 21.5, dy, 0.0), (cx0 + 26, dy * 1.2, -2.0), (cx0 + 32, dy * 1.8, -6.0),
                        (cx0 + 44, dy * 2.4, -8.0)], 6)
            it.append(prepare(tube(p, 0.65), c, "plastic", True, 50))
    return clean(it)


def tt_robot():
    """TT motor in robot coordinates (as dog_generator.tt_motor())."""
    return place(tt_motor(wires=False), (np.eye(3), np.array([g.X_SHAFT, 0.0, g.WALL_H - g.TT_T / 2])))


# ---------------------------------------------------------------- battery
def battery_holder(cells=True, wires=True):
    """2 x 18650 holder, open side up, length along x, bottom at z = 0."""
    bx, by, bz = g.BATT
    holder = box(-bx / 2, bx / 2, -by / 2, by / 2, 0, bz)
    zc = 11.0
    for sy in (1, -1):
        yc = sy * 10.0
        holder = holder - cyl_x(yc, zc, -bx / 2 + 3.0, bx / 2 - 3.0, 9.6, 48) - \
            box(-bx / 2 + 3.0, bx / 2 - 3.0, yc - 7.6, yc + 7.6, zc, 40)
        holder = holder - box(-bx / 2 + 12, bx / 2 - 12, yc - 5, yc + 5, -1, 1.2)
    it = [I(holder, (26, 26, 28), "plastic")]
    for k, sy in enumerate((1, -1)):
        yc = sy * 10.0
        neg_x = -1 if k == 0 else 1                      # series: cells point opposite ways
        x_neg, x_pos = neg_x * (bx / 2 - 3.0), -neg_x * (bx / 2 - 3.0)
        it.append(I(cyl_x(yc, zc, -bx / 2 + 3.0, -bx / 2 + 3.6, 6.0, 32) + cyl_x(yc, zc, bx / 2 - 3.6, bx / 2 - 3.0, 6.0, 32),
                    SILVER, "metal"))
        spring = []
        for j in range(5):
            xx = x_neg - neg_x * (0.6 + j * 1.1)
            rr = 5.0 - j * 0.6
            spring.append(cyl_x(yc, zc, min(xx, xx - neg_x * 0.5), max(xx, xx - neg_x * 0.5), rr, 28) -
                          cyl_x(yc, zc, -100, 100, rr - 0.55, 28))
        it.append(I(union(spring), SILVER, "metal"))
        if cells:
            ca, cb = (x_neg - neg_x * 6.2, x_pos + neg_x * 1.6)
            x0, x1 = min(ca, cb), max(ca, cb)
            cell = cyl_x(yc, zc, x0, x1, 9.25, 64)
            it.append(I(cell, CELL_BLUE if k == 0 else (40, 140, 90), "glossy"))
            band = cyl_x(yc, zc, (x0 + x1) / 2 - 8, (x0 + x1) / 2 + 8, 9.3, 64) ^ box(-100, 100, -100, 100, zc + 2, 100)
            it.append(I(band, (230, 232, 236), "glossy"))
            pos_end = x1 if neg_x < 0 else x0
            nub = cyl_x(yc, zc, pos_end - 0.1, pos_end + 1.0, 2.6, 24) if neg_x < 0 else \
                cyl_x(yc, zc, pos_end - 1.0, pos_end + 0.1, 2.6, 24)
            it.append(I(nub, SILVER, "metal"))
            ring = cyl_x(yc, zc, pos_end - 0.15, pos_end + 0.15, 8.6, 48) - cyl_x(yc, zc, -100, 100, 3.2, 32)
            it.append(I(ring, (240, 240, 236), "plastic"))
    if wires:
        for dy, c in ((-3.0, WIRE_RED), (3.0, WIRE_BLACK)):
            p = spline([(bx / 2 - 1, dy, 3.0), (bx / 2 + 6, dy * 1.3, 1.2), (bx / 2 + 16, dy * 2.2 + 4, 0.9),
                        (bx / 2 + 26, dy * 2.6 + 12, 0.9)], 6)
            it.append(prepare(tube(p, 0.8), c, "plastic", True, 50))
    return clean(it)


def battery_robot():
    """Holder upside down under the floor (cells facing down), as in dog_generator.hw_static()."""
    return place(battery_holder(wires=False), (rot_x(180.0), np.array([g.BATT_X, 0.0, 0.0])))


# ---------------------------------------------------------------- MP1584EN buck
def buck(wires=True):
    """MP1584EN 5 V 3 A mini buck, 22 x 17 mm, components up, underside at z = 0."""
    L, Wd, t = 22.0, 17.0, 1.2
    holes = [(sx * (L / 2 - 1.6), sy * (Wd / 2 - 1.6), 0.6) for sx in (1, -1) for sy in (1, -1)]
    it = [I(pcb(-L / 2, L / 2, -Wd / 2, Wd / 2, 0, t, 0.4, holes), PCB_GREEN, "pcb", True, 30)]
    it.append(I(hole_rings(holes, t, 0.75), TIN, "metal"))
    ind = g.extrude(g.rrect(-5.0, 1.0, -1.0, 4.6, 1.2), t, t + 4.5)
    it.append(I(ind, (56, 56, 60), "plastic"))
    it.append(I(text_top("100", 1.4, -2.0, 1.8, t + 4.5), (200, 200, 200), "matte", False))
    it.append(I(box(2.0, 6.9, -6.0, -2.1, t, t + 1.5), BLACK))
    it.append(I(union([box(2.3 + k * 1.27, 2.7 + k * 1.27, y0, y1, t, t + 0.5) for k in range(4)
                       for y0, y1 in ((-6.6, -6.0), (-2.1, -1.5))]), TIN, "metal"))
    pot = box(3.0, 7.8, 0.6, 5.4, t, t + 3.6)
    it.append(I(pot, (40, 92, 206), "plastic"))
    it.append(I(cyl_z(5.4, 3.0, t + 3.6, t + 4.2, 1.1, 24) - box(4.0, 6.8, 2.85, 3.15, t + 3.9, t + 5), BRASS, "metal"))
    caps = [box(-8.6, -6.0, -6.5, -5.2, t, t + 1.2), box(-8.6, -6.0, 5.0, 6.3, t, t + 1.2),
            box(7.6, 9.4, -2.0, 0.0, t, t + 1.1), box(-3.0, 0.2, -6.6, -5.0, t, t + 1.2)]
    it.append(I(union(caps), (196, 160, 112), "plastic"))
    it.append(I(box(-4.0, 0.6, -4.2, -2.0, t, t + 2.0), BLACK))
    it.append(I(box(-0.2, 0.6, -4.2, -2.0, t + 2.0, t + 2.04), (200, 200, 200), "matte"))
    for (sx, sy), s in zip(((-1, 1), (-1, -1), (1, 1), (1, -1)), ("IN+", "IN-", "OUT+", "OUT-")):
        it.append(I(text_top(s, 0.9, sx * (L / 2 - 4.6), sy * (Wd / 2 - 1.6), t, tracking=0.0), SILK, "matte", False))
    if wires:
        for (sx, sy), c in zip(((-1, 1), (-1, -1), (1, 1), (1, -1)), (WIRE_RED, WIRE_BLACK, WIRE_RED, WIRE_BLACK)):
            x, y = sx * (L / 2 - 1.6), sy * (Wd / 2 - 1.6)
            p = spline([(x, y, t + 0.8), (x + sx * 3, y, t + 1.6), (x + sx * 9, y + sy * 1.5, 0.9),
                        (x + sx * 16, y + sy * 3.0, 0.9)], 6)
            it.append(prepare(tube(p, 0.7), c, "plastic", True, 50))
            it.append(I(cyl_z(x, y, t, t + 0.9, 1.0, 16), TIN, "metal"))
    return clean(it)


def buck_robot():
    """Under the floor, components facing down."""
    x = (g.BUCK[0] + g.BUCK[1]) / 2
    return place(buck(wires=False), (rot_x(180.0), np.array([x, 0.0, 0.0])))


# ---------------------------------------------------------------- small parts
def rocker():
    """KCD1 mini rocker switch standing on its tabs."""
    it = [I(union([box(-0.4, 0.4, y - 2.4, y + 2.4, 0, 6.0) for y in (-3.6, 3.6)]), SILVER, "metal")]
    it.append(I(box(-6.5, 6.5, -9.5, 9.5, 6.0, 17.0), BLACK))
    it.append(I(box(-7.6, 7.6, -10.6, 10.6, 17.0, 19.0) - box(-5.8, 5.8, -8.6, 8.6, 18.0, 20), BLACK))
    rock = box(-5.6, 5.6, -8.4, 8.4, 17.5, 21.5).rotate((8, 0, 0)).translate((0, 0, -0.9))
    rock = rock ^ box(-10, 10, -10, 10, 18.0, 30)
    it.append(I(rock, (30, 30, 32), "glossy"))
    it.append(I(box(-0.5, 0.5, 3.0, 6.2, 22.0, 22.12).rotate((8, 0, 0)).translate((0, 0, -0.9)), SILK, "matte"))
    ring = cyl_z(0, -4.4, 20.1, 20.2, 1.5, 24) - cyl_z(0, -4.4, 20, 21, 1.0, 24)
    it.append(I(ring.rotate((8, 0, 0)).translate((0, 0, 0.0)), SILK, "matte", False))
    return clean(it)


def buzzer():
    it = [I(cyl_z(0, 0, 0, 1.4, 5.6, 40), PCB_GREEN, "pcb")]
    it.append(I(cyl_z(0, 0, 1.4, 9.0, 6.0, 48) - cyl_z(0, 0, 8.0, 10, 1.0, 20), BLACK))
    it.append(I(cyl_z(0, 0, 8.4, 8.5, 1.0, 20), (6, 6, 6), "matte"))
    it.append(I(text_top("+", 2.0, -3.6, 0.0, 9.0), SILK, "matte", False))
    return clean(it)


DRV_RED = (196, 30, 36)


def drv8833():
    """Red DRV8833 dual motor driver module (19 x 17 mm), 2 x 6 header pins up. PCB underside z = 0."""
    L, Wd, z0 = 19.0, 17.0, 0.0
    zt = z0 + 1.6
    it = [I(pcb(-L / 2, L / 2, -Wd / 2, Wd / 2, z0, 1.6, 0.8), DRV_RED, "pcb", True, 30)]
    it.append(I(box(-2.5, 2.5, -3.0, 3.0, zt, zt + 1.0), BLACK))                     # the DRV8833 chip
    for x in (-L / 2 + 1.6, L / 2 - 1.6):
        it.append(I(box(x - 1.27, x + 1.27, -7.62, 7.62, zt, zt + 2.5), BLACK))       # header bases
        it.append(I(pin_row(6, 2.54, -6.35, x, zt, zt + 8.5, axis="y"), GOLD, "gold"))
    for k, s_ in enumerate(["IN1", "IN2", "IN3", "IN4", "EEP", "ULT"]):
        it.append(I(text_top(s_, 0.9, -L / 2 + 4.2, -6.35 + k * 2.54, zt, tracking=0.02), SILK, "matte", False))
    for k, s_ in enumerate(["OUT1", "OUT2", "OUT3", "OUT4", "GND", "VCC"]):
        it.append(I(text_top(s_, 0.9, L / 2 - 5.4, -6.35 + k * 2.54, zt, tracking=0.02), SILK, "matte", False))
    it.append(I(text_top("DRV8833", 1.3, -4.2, -6.4, zt, tracking=0.02), SILK, "matte", False))
    return clean(it)


def transistor():
    """TO-92 lying on its back (flat face up), legs towards -y."""
    body = cyl_z(0, 0, 0, 4.8, 2.4, 40) ^ box(-5, 5, -5, 1.0, -1, 10)
    m_body = body.rotate((90, 0, 0))                           # flat face -> +z
    it = [I(m_body.translate((0, 0, 2.4)), BLACK)]
    legs = union([box(x - 0.23, x + 0.23, -14.0, 0.2, 2.2, 2.6) for x in (-1.27, 0, 1.27)])
    it.append(I(legs, TIN, "metal"))
    it.append(I(text_top("S8050", 0.75, 0, -2.4, 3.4, tracking=0.0, rot=90), SILK, "matte", False))
    return clean(it)


def axial(body_col, bands, r=1.2, L=6.3, lead=11.0, band_w=0.55, diode=False):
    z = r
    it = []
    if diode:
        it.append(I(cyl_x(0, z, -L / 2, L / 2, r, 32), BLACK))
    else:
        it.append(I(cyl_x(0, z, -L / 2 + 1.2, L / 2 - 1.2, r * 0.9, 32) + cyl_x(0, z, -L / 2, -L / 2 + 1.6, r, 32) +
                    cyl_x(0, z, L / 2 - 1.6, L / 2, r, 32), body_col))
    for xb, c in bands:
        it.append(I(cyl_x(0, z, xb - band_w / 2, xb + band_w / 2, (r if diode else r * 0.92) + 0.03, 32), c,
                    "metal" if diode else "plastic"))
    it.append(I(cyl_x(0, z, -L / 2 - lead, L / 2 + lead, 0.3, 12), TIN, "metal"))
    return clean(it)


BANDS = {"1k": [(165, 92, 42), BLACK, (210, 40, 30)], "2k": [(210, 40, 30), BLACK, (210, 40, 30)],
         "10k": [(165, 92, 42), BLACK, (240, 140, 20)]}


def resistor(val):
    c = BANDS[val]
    return axial((222, 196, 150), [(-2.0, c[0]), (-1.1, c[1]), (-0.2, c[2]), (2.0, (212, 172, 72))])


def diode():
    return axial(BLACK, [(2.3, (200, 200, 205))], r=1.35, L=5.2, lead=12.0, band_w=0.8, diode=True)


def screw_m3(L=10.0):
    """M3 pan-head screw lying on its side along +x (head at x = 0)."""
    zc = 2.75
    head = cyl_x(0, zc, -2.0, 0.0, 2.75, 40)
    head = head - box(-2.5, -1.2, -0.3, 0.3, -10, 10)
    head = head - box(-2.5, -1.2, -10, 10, zc - 0.3, zc + 0.3)
    shank = cyl_x(0, zc, 0, L, 1.3, 24)
    thr = union([cyl_x(0, zc, 0.25 + k * 0.5, 0.5 + k * 0.5, 1.5, 24) for k in range(int(L / 0.5) - 1)])
    return clean([I(head, SILVER, "metal"), I(shank + thr, SILVER, "metal")])


def nut_m3():
    m = cyl_z(0, 0, 0, 2.4, 3.15, 6) - cyl_z(0, 0, -1, 3, 1.5, 24)
    return clean([I(m.rotate((0, 0, 30)), SILVER, "metal", False)])


def jumpers(colours, length=110.0, spread=3.2, bend=18.0):
    """Bundle of F-F Dupont jumper wires lying on the table, along x."""
    it = []
    n = len(colours)
    for k, c in enumerate(colours):
        y = (k - (n - 1) / 2) * spread
        ctrl = [(-length / 2, y, 1.3), (-length / 4, y + bend * 0.6, 1.0), (0, y + bend * 0.2 + k * 0.6, 1.0),
                (length / 4, y - bend * 0.5, 1.0), (length / 2, y - bend * 0.1, 1.3)]
        p = spline(ctrl, 10)
        it.append(prepare(tube(p, 0.75, 10), c, "plastic", True, 50))
        it += dupont(p, 1)
        it += dupont(p[::-1].copy(), 1)
    return clean(it)


# ---------------------------------------------------------------- robot pictures / animation
def servo_robot(kind="MG90S"):
    """Servo for the robot model (no cable): same frame as dog_generator.servo_body()."""
    return servo(kind, cable=False, horn=False)


def shield_robot():
    z0 = g.FLOOR_T + g.PAD_H
    return place(nano_shield(True, 0.0), (np.eye(3), np.array([g.BOARD_CX, 0.0, z0])))
