#!/usr/bin/env python3
"""
NAFSAN DOG R1 - parametric 3D model generator
=============================================
4-legged robot dog: Arduino Nano on a Nano expansion (I/O shield) board, 8 x SG90 / MG90S micro
servos for the legs (2 per leg: shoulder/hip + knee, dog-style legs that swing front-to-back),
1 x SG90 neck servo that turns the head, HC-SR04 ultrasonic "eyes" in the head, a yellow TT gear
motor that wags the tail through a crank, HC-05 Bluetooth, 2 x 18650 cells + 5 V buck converter.

Run:   python dog_generator.py           (writes CAD/build/*.stl and Images/*.png)
Then:  python check_fit.py               (fit / collision tests - must say ALL CHECKS PASSED)
       python bed_layouts.py             (200 x 200 mm print beds -> STL/)
Needs: pip install manifold3d numpy pillow

All dimensions in millimetres.  Coordinate system of the assembled robot:
  x = forward, y = left, z = up, z = 0 is the UNDERSIDE of the chassis floor.

Printed parts:
  chassis     - floor + walls; the 4 hip servos sit in the side walls (shaft pointing outward)
  cover       - the dog's back: neck servo, tail motor, power switch, tail pivot, branding
  head        - on the neck servo; holds the HC-SR04 (its two transducers are the eyes)
  thigh x4    - on the hip servo horn; carries the knee servo (all 4 identical)
  shin x4     - on the knee servo horn; ends in the foot (all 4 identical)
  crank       - press-fits on the TT motor shaft
  tail        - slotted lever on a pivot screw; the crank pin wags it left and right
"""
import math
import os
import struct
import zlib
from functools import lru_cache

import numpy as np
from manifold3d import CrossSection, FillRule, JoinType, Manifold, OpType

import lego
import text3d

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
STL_DIR = os.path.join(HERE, "build")
IMG_DIR = os.path.join(ROOT, "Images")

# ============================ PARAMETERS ===================================
SEG = 64

# ---- SG90 micro servo (measure yours; values are typical TowerPro-style SG90 / MG90S) ----
SV_L = 22.8            # case length
SV_W = 12.2            # case width
SV_H = 22.7            # case height (bottom -> top of case, without the gear dome)
SV_SHAFT_END = 5.9     # shaft centre -> nearest end of the case
FL_L = 32.4            # flange (mounting ears) overall length
FL_T = 2.5             # flange thickness
FL_Z = 15.9            # case bottom -> underside of the flange
FL_HOLE = 27.8         # flange screw hole spacing
DOME_R, DOME_TOP = 5.9, 26.0       # round gear dome on top of the case
SPLINE_R = 2.4
HORN_TOP = 32.4        # case bottom -> top face of the fitted horn
HORN_T = 1.6           # single-arm horn: arm thickness
HORN_HUB_R, HORN_HUB_H = 3.6, 4.0
HORN_ARM = 15.0        # hub centre -> centre of the rounded arm tip
HORN_ROOT_W, HORN_TIP_W = 5.8, 4.0
HORN_FIT = 0.2         # clearance around the horn in the pockets
SV_FIT = 0.3           # clearance around a servo case
PILOT = 2.0            # pilot hole for the M2 self-tapping screws that come with the servo (was 1.7: too tight in
#                        PLA, screws snapped). Screws loose? 1.9. Still hard to turn? 2.1.
PILOT_SEG = 40         # round pilot holes (a coarse polygon prints smaller than its nominal size)

# ---- studs that fit LEGO(R) bricks: 8 (2 x 4) on the roof, 2 front, 2 back; 8 sockets (2 x 4) under the body ----
LEGO_PITCH = lego.PITCH                      # 8 mm brick grid (sizes and fit tuning: see lego.py)
STUD_D, STUD_H = lego.STUD_D, lego.STUD_H
SOCKET_D, SOCKET_DEPTH = lego.SOCKET_D, lego.SOCKET_DEPTH
STUD_END_Z = 35.0                            # height of the front / back studs (above the USB hole at the back)
ROOF_MOUNT = (4.0, 0.0, 90.0)                # 2 x 4 studs on the roof, between the two text lines (x, y, turn)
STUDS_TOP = lego.points(*ROOF_MOUNT)
UNDER_MOUNT = (45.0, 21.5, 90.0)             # 2 x 4 sockets under the floor, beside the buck converter
SOCKETS_UNDER = lego.points(*UNDER_MOUNT)

# ---- honeycomb (same pattern as NAFSAN ROBOTICS R1 shell v2) ----
HEX_FLAT = 2.6         # hex hole: 5.2 mm across the flats
HEX_PITCH_A = 6.6      # column spacing
HEX_PITCH_B = 7.6      # spacing along a column (webs between holes 2.4 mm)
HEX_KEEP = 3.0         # solid plastic kept round every screw hole, window, text and stud

# ---- chassis ----
BODY_X, BODY_Y, BODY_R = 64.0, 33.0, 8.0     # outline: x -64..64, y -33..33, corner radius
FLOOR_T, WALL_T, END_T = 3.0, 3.5, 3.0
WALL_H = 44.0                                # wall top = cover underside
HIP_X, HIP_Z = 50.0, 26.0                    # hip (shoulder) axes at (+-HIP_X, +-BODY_Y, HIP_Z)
POSTS = [(60.0, 26.0), (60.0, -26.0), (-60.0, 26.0), (-60.0, -26.0)]   # cover screws
M3, M3_TAP = 3.4, 2.6
NOTCH_X = 36.0                               # knee-servo cable notches in the side-wall tops
PAD_H = 4.0                                  # board pads (the battery straps pass under the board)

# ---- cover ----
ROOF_T = 4.0
TOP = WALL_H + ROOF_T                        # roof top (48)
SWITCH = (36.0, 18.0, 13.2, 19.2)            # KCD1 mini rocker cut-out (x, y, size x, size y)
X_NECK = 46.0                                # neck servo shaft
CABLE_SLOT = (23.0, 29.0, -14.0, -8.0)       # head cable into the body
BRAND, MODEL = "NAFSAN", "DOG R1"
ENGRAVE = 0.8

# ---- legs ----
L1, L2 = 45.0, 50.0                          # thigh (hip -> knee), shin (knee -> foot centre)
THIGH_OUT = 3.4                              # thigh outer face above the hip horn top (knee servo ears rest here)
SHIN_OUT = 3.6
RIB_D = 6.0                                  # depth of the 2 stiffening ribs on the thigh's inner face
FOOT_R = 6.0
STAND_H = 80.0                               # hip axis above the ground in the standing pose

# ---- TT gear motor (yellow, double shaft) - same numbers as NAFSAN ROBOTICS R1 ----
TT_T, TT_H = 18.8, 22.5                      # thickness (along the shaft), height
TT_FRONT, TT_LEN = 11.0, 70.0                # gearbox front end -> shaft, overall length
TT_HOLE_DX, TT_HOLE_DY = 20.0, 8.75          # shaft -> the 2 mounting holes
TT_SHAFT_L = 9.0                             # shaft sticks out this far past each gearbox face
SHAFT_D, SHAFT_FLAT = 5.75, 3.95             # crank hole for the TT D-shaft (5.4 mm, 3.7 mm across the flats).
#   Printed holes shrink about 0.2 mm, so this prints as a snug push fit. Too loose: make both 0.1 smaller.
#   Still too tight: 0.1 bigger (or run a 5.5 mm drill through it).
SHAFT_CHAMFER = 0.6                          # lead-in at the hole entrance (beats the first-layer squish)
X_SHAFT = -40.0                              # motor shaft position (motor hangs under the roof, shaft up)

# ---- tail mechanism ----
PIVOT_D = 18.0                               # tail pivot is this far behind the motor shaft
CRANK_R = 6.0                                # crank pin radius -> tail swing = asin(6/18) = +-19.5 deg
PIN_R = 2.5
CRANK_Z0 = TOP - 2.0 + 0.6                   # crank sits in a 2 mm recess in the roof
LEVER_Z0, LEVER_Z1 = 55.0, 59.0

# ---- head ----
HEAD_XF, HEAD_XB = 21.0, -20.0               # head front face / open back (from the neck axis)
HEAD_W = 2.4                                 # head wall thickness
SR04_PCB = (45.0, 20.0, 1.6)
SR04_EYE_R, SR04_EYE_DY, SR04_EYE_L = 8.0, 13.0, 12.0
SR04_STANDOFF = 4.5                          # board front face -> inside of the head's front wall
CHIN_T = 4.0

# ---- electronics (for the fit tests) ----
BOARD = (60.0, 56.0)                         # Nano expansion board used in the fit test (boards vary)
BOARD_CX = 0.0
BATT = (77.0, 41.0, 21.0)                    # 2 x 18650 holder, under the floor
BATT_X = -12.0
STRAP_X = 14.0
BUCK = (34.0, 56.0, -8.5, 8.5)               # under the floor, in front of the battery
HC05 = (-10.0, 17.0, -27.0, -14.0)           # stuck under the roof (x0, x1, y0, y1)
BUZZER = (-46.0, -10.0, 6.0)
DRV = (-50.5, 6.5, 18.5, 16.5)              # DRV8833 tail-motor driver: foam tape on the floor (x, y, size x, size y)

# ---- derived ----
CASE_X0, CASE_X1 = -(SV_L - SV_SHAFT_END), SV_SHAFT_END
CASE_CX = (CASE_X0 + CASE_X1) / 2
FL_X0, FL_X1 = CASE_CX - FL_L / 2, CASE_CX + FL_L / 2
FL_HOLES = (CASE_CX - FL_HOLE / 2, CASE_CX + FL_HOLE / 2)
Y_HORN = BODY_Y - FL_Z + HORN_TOP            # hip horn top face (thigh frame origin), |y|
W_KNEE = THIGH_OUT - FL_Z                    # knee servo case bottom, thigh frame
W_KHORN = W_KNEE + HORN_TOP                  # knee horn top face, thigh frame
Z_NECK = TOP - FL_Z + HORN_TOP               # neck horn top face (head frame origin)
X_PIVOT = X_SHAFT - PIVOT_D
SHAFT_TOP = WALL_H + TT_SHAFT_L
SR04_X = HEAD_XF - HEAD_W - SR04_STANDOFF    # front face of the HC-SR04 board (head frame)
SR04_Z0 = CHIN_T - 1.8 + 17.5                # underside of the HC-SR04 board (pins + plugs below it)
EYE_Z = SR04_Z0 + SR04_PCB[1] / 2
LEGS = ["FL", "FR", "RL", "RR"]
HIPS = {"FL": (HIP_X, 1), "FR": (HIP_X, -1), "RL": (-HIP_X, 1), "RR": (-HIP_X, -1)}
NAME = {"FL": "front-left", "FR": "front-right", "RL": "rear-left", "RR": "rear-right"}

# ============================ HELPERS ======================================


def box(x0, x1, y0, y1, z0, z1):
    return Manifold.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def cyl_z(x, y, z0, z1, r, seg=SEG):
    return Manifold.cylinder(z1 - z0, r, r, seg).translate((x, y, z0))


def cyl_y(x, z, y0, y1, r, seg=SEG):
    return Manifold.cylinder(y1 - y0, r, r, seg).rotate((-90, 0, 0)).translate((x, y0, z))


def cyl_x(y, z, x0, x1, r, seg=SEG):
    return Manifold.cylinder(x1 - x0, r, r, seg).rotate((0, 90, 0)).translate((x0, y, z))


def circle(x, y, r, seg=SEG):
    return CrossSection.circle(r, seg).translate((x, y))


def rrect(x0, x1, y0, y1, r):
    return CrossSection.square((x1 - x0, y1 - y0)).translate((x0, y0)).offset(-r, JoinType.Round).offset(
        r, JoinType.Round, circular_segments=SEG)


def hull2(*cs):
    return CrossSection.batch_hull(list(cs))


def extrude(cs, z0, z1):
    return cs.extrude(z1 - z0).translate((0, 0, z0))


def extrude_x(cs_yz, x0, x1):
    """Extrude a (y, z) cross-section along +x from x0 to x1."""
    m = cs_yz.extrude(x1 - x0)                    # (y, z, x)
    m = m.transform(np.array([[0, 0, 1, x0], [1, 0, 0, 0], [0, 1, 0, 0.0]]))
    return m


def extrude_y(cs_xz, y0, y1):
    """Extrude an (x, z) cross-section along +y from y0 to y1."""
    m = cs_xz.extrude(y1 - y0)                    # (x, z, y)
    return m.transform(np.array([[1, 0, 0, 0], [0, 0, 1, y0], [0, 1, 0, 0.0]]))


def union(parts):
    parts = [p for p in parts if p is not None and not p.is_empty()]
    return Manifold.batch_boolean(parts, OpType.Add) if parts else Manifold()


def mat(R, t):
    return np.hstack([np.asarray(R, float), np.asarray(t, float).reshape(3, 1)])


def rot_z(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def apply(m, T):
    """T = (R, t): x' = R x + t."""
    return m.transform(mat(*T))


def compose(A, B):
    """A after B."""
    return (A[0] @ B[0], A[0] @ B[1] + A[1])


def inv(T):
    R, t = T
    return R.T, -R.T @ t


def pt(T, p):
    return T[0] @ np.asarray(p, float) + T[1]


def flip_z(m):
    m = m.rotate((180, 0, 0))
    return m.translate((0, 0, -m.bounding_box()[2]))


def save_stl(m, name, folder=None):
    mesh = m.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3].astype(np.float32)
    t = np.asarray(mesh.tri_verts).astype(np.int64)
    tri = v[t]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    ln = np.linalg.norm(n, axis=1, keepdims=True)
    n = (n / np.where(ln == 0, 1, ln)).astype(np.float32)
    rec = np.zeros(len(t), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    rec["n"], rec["v"] = n, tri
    path = os.path.join(folder or STL_DIR, name)
    with open(path, "wb") as f:
        f.write(b"NAFSAN DOG R1 - " + name.encode()[:63].ljust(64, b" "))
        f.write(struct.pack("<I", len(t)))
        f.write(rec.tobytes())
    bb = m.bounding_box()
    print(f"  {name:44s} {len(t):7d} tris  {bb[3]-bb[0]:6.1f} x {bb[4]-bb[1]:6.1f} x {bb[5]-bb[2]:5.1f} mm"
          f"  {m.volume()/1000:5.1f} cm3")
    return path


# ============================ SERVO + HORN =================================

def horn_cs(grow=0.0, ang=0.0):
    """Single-arm SG90 horn outline (arm along +x before rotating by ang degrees)."""
    arm = hull2(circle(0, 0, HORN_ROOT_W / 2 + grow), circle(HORN_ARM, 0, HORN_TIP_W / 2 + grow))
    return (arm + circle(0, 0, HORN_HUB_R + grow)).rotate(ang)


def sg90(horn=False, horn_ang=0.0):
    """SG90 in its own frame: shaft = +z through (0,0), case bottom at z = 0, case towards -x.
    Returns list of (name, Manifold)."""
    hw = SV_W / 2
    parts = [("case", box(CASE_X0, CASE_X1, -hw, hw, 0, SV_H)),
             ("flange", box(FL_X0, FL_X1, -hw, hw, FL_Z, FL_Z + FL_T)),
             ("dome", cyl_z(0, 0, SV_H, DOME_TOP, DOME_R)),
             ("spline", cyl_z(0, 0, DOME_TOP, HORN_TOP - HORN_HUB_H, SPLINE_R)),
             ("cable", box(CASE_X0 - 3.0, CASE_X0, -1.6, 1.6, 1.0, 4.0)),
             ("screws", union([cyl_z(x, 0, FL_Z + FL_T, FL_Z + FL_T + 1.4, 1.9) for x in FL_HOLES]))]
    if horn:
        parts.append(("horn", horn_model(horn_ang).translate((0, 0, HORN_TOP))))
    return parts


def horn_model(ang=0.0):
    """Fitted horn, top face at z = 0 (hub below it)."""
    return extrude(circle(0, 0, HORN_HUB_R), -HORN_HUB_H, 0) + extrude(horn_cs(0.0, ang), -HORN_T, 0)


def servo_body():
    return union([m for n, m in sg90()])


# ============================ FRAMES =======================================

def d_dir(a):
    """Unit vector at angle a (deg) from straight down, positive = towards the front."""
    r = math.radians(a)
    return np.array([math.sin(r), 0.0, -math.cos(r)])


def T_hip_servo(leg):
    """Hip servo frame -> robot. Shaft points outward, case hangs below the shaft."""
    hx, s = HIPS[leg]
    R = np.array([[0, s, 0], [0, 0, s], [1, 0, 0.0]])
    return R, np.array([hx, s * (BODY_Y - FL_Z), HIP_Z])


def T_thigh(leg, a1=0.0):
    """Thigh frame (u = along the thigh to the knee, v, w = outward) -> robot.
    a1 = thigh angle from straight down, + = forward."""
    hx, s = HIPS[leg]
    u = d_dir(a1)
    w = np.array([0, s, 0.0])
    v = np.cross(w, u)
    return np.column_stack([u, v, w]), np.array([hx, s * Y_HORN, HIP_Z])


T_KNEE_SERVO = (np.eye(3), np.array([L1, 0.0, W_KNEE]))       # knee servo frame -> thigh frame


def T_shin(leg, a1=0.0, k=90.0):
    """Shin frame (p = along the shin to the foot, q, w = outward) -> robot.
    k = knee bend: 0 = straight leg, 90 = shin at right angles to the thigh (calibration pose)."""
    hx, s = HIPS[leg]
    Rt, tt = T_thigh(leg, a1)
    p = d_dir(a1 + k)
    w = np.array([0, s, 0.0])
    q = np.cross(w, p)
    return np.column_stack([p, q, w]), pt((Rt, tt), (L1, 0, W_KHORN))


def T_neck_servo():
    return np.eye(3), np.array([X_NECK, 0.0, TOP - FL_Z])


def T_head(pan=0.0):
    return rot_z(pan), np.array([X_NECK, 0.0, Z_NECK])


def T_lever(theta=0.0):
    return rot_z(theta), np.array([X_PIVOT, 0.0, 0.0])


def T_crank(phi=0.0):
    return rot_z(phi), np.array([X_SHAFT, 0.0, 0.0])


def tail_angle(phi):
    """Tail lever angle (deg) for crank angle phi (deg). The pin rides in the lever's slot."""
    p = math.radians(phi)
    return math.degrees(math.atan2(CRANK_R * math.sin(p), PIVOT_D + CRANK_R * math.cos(p)))


# ============================ INVERSE KINEMATICS ===========================

def ik(x, h):
    """Foot centre at x forward of the hip axis and h below it -> (a1, k) in degrees. Knees point back."""
    d = math.hypot(x, h)
    d = min(max(d, abs(L1 - L2) + 1.0), L1 + L2 - 0.5)
    phi = math.degrees(math.atan2(x, h))
    beta = math.degrees(math.acos((L1 * L1 + d * d - L2 * L2) / (2 * L1 * d)))
    gamma = math.degrees(math.acos((L1 * L1 + L2 * L2 - d * d) / (2 * L1 * L2)))
    return phi - beta, 180.0 - gamma


STAND = ik(0.0, STAND_H - FOOT_R)
Z_GROUND = HIP_Z - STAND_H


# ============================ PRINTED PARTS ================================

def outline(shrink=0.0):
    return rrect(-BODY_X + shrink, BODY_X - shrink, -BODY_Y + shrink, BODY_Y - shrink, max(BODY_R - shrink, 1.0))


def hex_cs(r_flat):
    """Hexagon with flat top and bottom (r_flat = half the size across the flats)."""
    rc = r_flat / math.cos(math.radians(30))
    return CrossSection([[(rc * math.cos(math.radians(60 * i)), rc * math.sin(math.radians(60 * i)))
                          for i in range(6)]])


def honeycomb(allowed, u0, u1, v0, v1):
    """Hex holes (2D, u/v plane) on the HEX_PITCH grid that lie fully inside the cross-section allowed."""
    out = []
    i0, i1 = int(math.floor(u0 / HEX_PITCH_A)) - 1, int(math.ceil(u1 / HEX_PITCH_A)) + 1
    j0, j1 = int(math.floor(v0 / HEX_PITCH_B)) - 1, int(math.ceil(v1 / HEX_PITCH_B)) + 1
    for i in range(i0, i1 + 1):
        u = i * HEX_PITCH_A
        for j in range(j0, j1 + 1):
            v = j * HEX_PITCH_B + (HEX_PITCH_B / 2 if i % 2 else 0)
            h = hex_cs(HEX_FLAT).translate((u, v))
            if (h - allowed).area() < 1e-6:
                out.append(h)
    return out


def lego_stud():
    """Stud that fits LEGO(R) bricks, standing on z = 0 (0.3 mm into the part), with a 0.3 mm lead-in on top."""
    return lego.stud()


def side_wall_holes():
    """Honeycomb in both side walls, between the hip servos and under the knee cable notches."""
    lim = BODY_X - BODY_R - 2.0
    allowed = rrect(-lim, lim, FLOOR_T + 3.0, WALL_H - 7.0, 0.1)
    keep = []
    for hx in (HIP_X, -HIP_X):
        w = SV_W / 2 + SV_FIT + HEX_KEEP
        keep.append(rrect(hx - w, hx + w, HIP_Z + CASE_X0 - SV_FIT - HEX_KEEP, HIP_Z + CASE_X1 + SV_FIT + HEX_KEEP, 0.1))
        keep += [circle(hx, HIP_Z + x, PILOT / 2 + HEX_KEEP + 1.0) for x in FL_HOLES]
    for sx in (1, -1):
        keep.append(rrect(sx * NOTCH_X - 3.5 - HEX_KEEP, sx * NOTCH_X + 3.5 + HEX_KEEP, WALL_H - 6 - HEX_KEEP,
                          WALL_H + 1, 0.1))
    allowed = allowed - CrossSection.batch_boolean(keep, OpType.Add)
    holes = honeycomb(allowed, -lim, lim, 0, WALL_H)
    if not holes:
        return []
    cs = CrossSection.batch_boolean(holes, OpType.Add)                       # (u = x, v = z)
    return [extrude_y(cs, s * (BODY_Y - WALL_T) - 1 if s > 0 else -BODY_Y - 1,
                      BODY_Y + 1 if s > 0 else -(BODY_Y - WALL_T) + 1) for s in (1, -1)]


def roof_holes():
    """Honeycomb in the roof, clear of the screws, servo window, switch, motor, tail, text, HC-05 and studs."""
    k = HEX_KEEP
    allowed = outline(4.0)
    keep = [circle(x, y, M3 / 2 + k + 2.0) for x, y in POSTS]
    keep.append(rrect(X_NECK + FL_X0 - 2, X_NECK + FL_X1 + 2, -SV_W / 2 - SV_FIT - k, SV_W / 2 + SV_FIT + k, 0.1))
    keep += [circle(X_NECK + x, 0, PILOT / 2 + k + 1.0) for x in FL_HOLES]
    sx, sy, lx, ly = SWITCH
    keep.append(rrect(sx - lx / 2 - k, sx + lx / 2 + k, sy - ly / 2 - k, sy + ly / 2 + k, 0.1))
    keep.append(circle(X_SHAFT, 0, 10.5 + k))                                 # crank recess
    keep += [circle(X_SHAFT + TT_HOLE_DX, s_ * TT_HOLE_DY, 3.2 + k) for s_ in (1, -1)]
    keep.append(circle(X_PIVOT, 0, 5.0 + k + 1.0))                            # tail pivot boss
    x0, x1, y0, y1 = CABLE_SLOT
    keep.append(rrect(x0 - k, x1 + k, y0 - k, y1 + k, 0.1))
    x0, x1, y0, y1 = HC05                                                     # HC-05 is stuck under the roof
    keep.append(rrect(x0 - 2, x1 + 2, y0 - 2, y1 + 2, 0.1))
    keep.append(lego.footprint(*ROOF_MOUNT, grow=k))                         # 2 x 4 brick on the studs
    badge = roof_badge()
    if badge is not None:
        keep.append(badge.offset(2.0, JoinType.Round))
    allowed = allowed - CrossSection.batch_boolean(keep, OpType.Add)
    holes = honeycomb(allowed, -BODY_X, BODY_X, -BODY_Y, BODY_Y)
    return [extrude(CrossSection.batch_boolean(holes, OpType.Add), WALL_H - 1, TOP + 1)] if holes else []


@lru_cache(maxsize=None)
def chassis():
    outer = extrude(outline(), 0, WALL_H)
    inner = extrude(rrect(-BODY_X + END_T, BODY_X - END_T, -BODY_Y + WALL_T, BODY_Y - WALL_T, BODY_R - WALL_T),
                    FLOOR_T, WALL_H + 1)
    c = outer - inner
    pads = [extrude(rrect(BOARD_CX + sx * 22 - 6, BOARD_CX + sx * 22 + 6, sy * 9 - 3.5, sy * 9 + 3.5, 1.5),
                    FLOOR_T - 0.5, FLOOR_T + PAD_H) for sx in (1, -1) for sy in (1, -1)]
    posts = union([cyl_z(x, y, FLOOR_T - 0.5, WALL_H, 3.2) for x, y in POSTS]) ^ outer
    c = union([c, posts] + pads)
    cut = [cyl_z(x, y, WALL_H - 12, WALL_H + 1, M3_TAP / 2) for x, y in POSTS]
    def wall_y(s):                       # y range just covering the side wall on side s
        return tuple(sorted((s * (BODY_Y - WALL_T - 1), s * (BODY_Y + 1))))

    for leg in LEGS:                                                           # hip servo windows
        hx, s = HIPS[leg]
        w = SV_W / 2 + SV_FIT
        cut.append(box(hx - w, hx + w, *wall_y(s), HIP_Z + CASE_X0 - SV_FIT, HIP_Z + CASE_X1 + SV_FIT))
        for x in FL_HOLES:                                                     # ear screw pilot holes
            cut.append(cyl_y(hx, HIP_Z + x, *wall_y(s), PILOT / 2, PILOT_SEG))
    for sx in (1, -1):                                                         # knee servo cable notches
        for sy in (1, -1):
            cut.append(box(sx * NOTCH_X - 3.5, sx * NOTCH_X + 3.5, *wall_y(sy), WALL_H - 6, WALL_H + 1))
    usb = extrude_x(rrect(-8.0, 8.0, 12.0, 27.0, 2.0), -BODY_X - 1, -BODY_X + END_T + 1)   # rear: USB
    cut.append(usb)
    for sx in (1, -1):                                                         # battery strap slots
        for sy in (1, -1):
            cut.append(extrude(rrect(BATT_X + sx * STRAP_X - 8.5, BATT_X + sx * STRAP_X + 8.5,
                                     sy * 22.75 - 1.25, sy * 22.75 + 1.25, 1.2), -1, FLOOR_T + 1))
    cut.append(extrude(rrect(36.0, 48.0, -16.0, -9.5, 3.2), -1, FLOOR_T + 1))   # battery / buck wires (clear of the sockets)
    badge = floor_badge()
    if badge is not None:
        cut.append(extrude(badge, -1, ENGRAVE * 0.75))
    cut += [cyl_z(x, y, -1, SOCKET_DEPTH, SOCKET_D / 2, 48) for x, y in SOCKETS_UNDER]   # 2 x 4 brick sockets
    cut += side_wall_holes()                                                  # honeycomb
    studs = []
    for sx in (1, -1):                                                        # brick studs, front and back
        for y in (-LEGO_PITCH / 2, LEGO_PITCH / 2):
            studs.append(lego_stud().rotate((0, sx * 90, 0)).translate((sx * BODY_X, y, STUD_END_Z)))
    return union([c] + studs) - union(cut)


def _text_cs(s, h, font, x0, y0, rot=0.0, tracking=0.0):
    """Text outline (reads along +x, letters up = +y), centred at (x0, y0), then rotated by rot deg."""
    cont, _ = text3d.text_outline(s, h, font, tracking)
    cs = CrossSection([[(u, v - h / 2) for u, v in c] for c in cont], FillRule.NonZero)
    return cs.rotate(rot).translate((x0, y0))


def roof_badge():
    try:
        a = _text_cs(BRAND, 7.0, "ariblk.ttf", -2.0, 19.0, 0.0, 0.08)
        b = _text_cs(MODEL, 6.0, "arialbd.ttf", -2.0, -19.0, 0.0, 0.3)
        return a + b
    except (FileNotFoundError, ValueError, KeyError, TypeError):
        return None


def floor_badge():
    """Underside of the floor, in the gap behind the battery: reads correctly from below."""
    try:
        return _text_cs("NAFSAN", 4.0, "arialbd.ttf", 0, 0, 90.0, 0.2).mirror((1, 0)).translate((-57.0, 0))
    except (FileNotFoundError, ValueError, KeyError, TypeError):
        return None


@lru_cache(maxsize=None)
def cover():
    c = extrude(outline(), WALL_H, TOP)
    boss = cyl_z(X_PIVOT, 0, TOP - 0.5, LEVER_Z0 - 0.2, 5.0)
    c = c + boss
    cut = [cyl_z(x, y, WALL_H - 1, TOP + 1, M3 / 2) for x, y in POSTS]
    w = SV_W / 2 + SV_FIT                                                      # neck servo window
    cut.append(extrude(rrect(X_NECK + CASE_X0 - SV_FIT, X_NECK + CASE_X1 + SV_FIT, -w, w, 0.35), WALL_H - 1, TOP + 1))
    cut += [cyl_z(X_NECK + x, 0, WALL_H - 1, TOP + 1, PILOT / 2, PILOT_SEG) for x in FL_HOLES]
    sx, sy, lx, ly = SWITCH
    cut.append(box(sx - lx / 2, sx + lx / 2, sy - ly / 2, sy + ly / 2, WALL_H - 1, TOP + 1))
    cut.append(cyl_z(X_SHAFT, 0, WALL_H - 1, TOP + 1, 4.6))                    # TT shaft + its boss
    cut.append(cyl_z(X_SHAFT, 0, TOP - 2.0, TOP + 1, 10.5))                    # crank recess
    for sy_ in (1, -1):                                                        # TT motor screws (counterbored)
        cut.append(cyl_z(X_SHAFT + TT_HOLE_DX, sy_ * TT_HOLE_DY, WALL_H - 1, TOP + 1, M3 / 2))
        cut.append(cyl_z(X_SHAFT + TT_HOLE_DX, sy_ * TT_HOLE_DY, TOP - 2.0, TOP + 1, 3.2))
    x0, x1, y0, y1 = CABLE_SLOT
    cut.append(extrude(rrect(x0, x1, y0, y1, 2.0), WALL_H - 1, TOP + 1))
    cut.append(cyl_z(X_PIVOT, 0, TOP - 2.0, LEVER_Z0 + 1, M3_TAP / 2))       # tail pivot screw
    badge = roof_badge()
    if badge is not None:
        cut.append(extrude(badge, TOP - ENGRAVE, TOP + 1))
    cut += roof_holes()                                                       # honeycomb
    c = union([c] + [lego_stud().translate((x, y, TOP)) for x, y in STUDS_TOP])  # 2 x 4 brick studs
    return c - union(cut)


# ---------------------------------------------------------------- head
HEAD_IN_Y = SR04_PCB[0] / 2 + 0.7                 # inside half-width of the skull (board +-22.5)
HEAD_TOP = SR04_Z0 + SR04_PCB[1] + 0.6 + HEAD_W    # top of the head (head frame)


def _head_profile(inside=False):
    """Front view of the head (y, z) in the head frame (z = 0 at the neck horn top face): a wide skull
    (holds the HC-SR04) over a narrower muzzle (the HC-SR04 plugs hang down into it)."""
    if inside:
        skull = rrect(-HEAD_IN_Y, HEAD_IN_Y, SR04_Z0, HEAD_TOP - HEAD_W, 0.8)
        muzzle = rrect(-15.0 + HEAD_W, 15.0 - HEAD_W, CHIN_T - 1.8, SR04_Z0 + 1.0, 1.6)
    else:
        skull = rrect(-HEAD_IN_Y - HEAD_W, HEAD_IN_Y + HEAD_W, SR04_Z0 - HEAD_W, HEAD_TOP, 4.0)
        muzzle = rrect(-15.0, 15.0, -1.8, SR04_Z0 + 2.0, 5.0)
    return skull + muzzle


@lru_cache(maxsize=None)
def head():
    """Head in the head frame: x forward from the neck axis, z = 0 at the neck horn top face.
    Printed face-down (front face on the bed). Open at the back: the HC-SR04 goes in from behind."""
    outer = extrude_x(_head_profile(), HEAD_XB, HEAD_XF)
    inner = extrude_x(_head_profile(inside=True), HEAD_XB - 1, HEAD_XF - HEAD_W)
    # floppy ears: 4 mm flaps on the front plane, hanging beside the skull
    ztop = HEAD_TOP
    for sy in (1, -1):
        ear = hull2(circle(sy * 22.0, ztop - 4.0, 5.0), circle(sy * 31.0, ztop - 22.0, 4.5))
        outer = outer + extrude_x(ear, HEAD_XF - 4.0, HEAD_XF)
    h = outer - inner                                                  # (the ears stay outside the skull)
    # stop pads for the HC-SR04 board (above and below the transducers)
    zb, zt = SR04_Z0, SR04_Z0 + SR04_PCB[1]
    pads = []
    for sy in (1, -1):
        for z0, z1 in ((zb + 0.2, zb + 1.9), (zt - 1.9, zt - 0.2)):
            y0, y1 = sorted((sy * 15.5, sy * 22.4))
            pads.append(box(SR04_X, HEAD_XF - HEAD_W + 0.1, y0, y1, z0, z1))
    h = union([h] + pads)
    cut = []
    for sy in (1, -1):                                                 # eyes
        cut.append(cyl_x(sy * SR04_EYE_DY, EYE_Z, HEAD_XF - HEAD_W - 1, HEAD_XF + 1, SR04_EYE_R + 0.3))
        cut.append(box(SR04_X - SR04_PCB[2] - 3.0 - 1.8, SR04_X - SR04_PCB[2] - 3.0,   # zip-tie slots
                       *sorted((sy * 21.0, sy * 27.0)), EYE_Z - 3.0, EYE_Z + 3.0))
    cut.append(extrude(horn_cs(HORN_FIT, 180.0), -2.8, 0.0))           # neck horn pocket (underside)
    cut.append(cyl_z(0, 0, -5, CHIN_T, 1.15))                         # horn screw
    cut.append(cyl_z(0, 0, 1.4, CHIN_T, 2.9))                         # screw head counterbore
    cut.append(cyl_z(0, 0, ztop - HEAD_W - 1, ztop + 1, 3.5))         # screwdriver hole in the top
    # engraved nose on the muzzle
    nose = hull2(circle(-3.2, 13.5, 2.2), circle(3.2, 13.5, 2.2), circle(0, 10.0, 1.8))
    cut.append(extrude_x(nose, HEAD_XF - ENGRAVE, HEAD_XF + 1))
    mouth = hull2(circle(0, 9.0, 0.6), circle(0, 5.5, 0.6))
    cut.append(extrude_x(mouth, HEAD_XF - ENGRAVE, HEAD_XF + 1))
    return h - union(cut)


# ---------------------------------------------------------------- legs
@lru_cache(maxsize=None)
def thigh():
    """Thigh in its own frame: origin = hip axis on the hip horn's top face, u = to the knee, w = outward.
    Printed outer face down."""
    shape = hull2(circle(0, 0, 9.5), rrect(L1 - 24.0, L1 + 13.0, -11.5, 11.5, 3.0))
    m = extrude(shape, -(HORN_T + 0.2), THIGH_OUT)
    ribs = [box(L1 - 22.0, L1 + 8.0, *sorted((sv * 7.4, sv * 11.5)), -(HORN_T + 0.2) - RIB_D, -1.0)
            for sv in (1, -1)]
    m = union([m] + ribs)
    w = SV_W / 2 + SV_FIT
    holes = [extrude(horn_cs(HORN_FIT), -(HORN_T + 0.2) - 1, 0.0),            # hip horn pocket
             cyl_z(0, 0, -5, 5, 1.15), cyl_z(0, 0, 1.4, THIGH_OUT + 1, 2.9),   # horn screw + head
             extrude(rrect(L1 + CASE_X0 - SV_FIT, L1 + CASE_X1 + SV_FIT, -w, w, 0.35), -20, 20)]  # knee servo
    holes += [cyl_z(L1 + x, 0, -20, 20, PILOT / 2, PILOT_SEG) for x in FL_HOLES]
    return m - union(holes)


@lru_cache(maxsize=None)
def shin():
    """Shin in its own frame: origin = knee axis on the knee horn's top face, p = to the foot, w = outward.
    Printed outer face down."""
    shape = hull2(circle(0, 0, 8.5), circle(L2, 0, FOOT_R))
    m = extrude(shape, -(HORN_T + 0.2), SHIN_OUT)
    holes = [extrude(horn_cs(HORN_FIT), -(HORN_T + 0.2) - 1, 0.0),
             cyl_z(0, 0, -5, 5, 1.15), cyl_z(0, 0, 1.4, SHIN_OUT + 1, 2.9),
             extrude(hull2(circle(16, 0, 2.5), circle(L2 - 14, 0, 2.0)), -5, 5)]       # lightening slot
    return m - union(holes)


# ---------------------------------------------------------------- tail mechanism
@lru_cache(maxsize=None)
def crank():
    """Crank in the motor-shaft frame (robot z). Printed disc down, pin up."""
    disc = cyl_z(0, 0, CRANK_Z0, CRANK_Z0 + 3.0, 9.0)
    hub = cyl_z(0, 0, CRANK_Z0, SHAFT_TOP + 1.0, 5.0)
    pin = cyl_z(CRANK_R, 0, CRANK_Z0, LEVER_Z1 + 1.0, PIN_R, 40)
    dhole = cyl_z(0, 0, CRANK_Z0 - 1, SHAFT_TOP + 0.3, SHAFT_D / 2, 48) ^ \
        box(-SHAFT_FLAT / 2, SHAFT_FLAT / 2, -5, 5, CRANK_Z0 - 2, SHAFT_TOP + 1)
    r0 = SHAFT_D / 2 + SHAFT_CHAMFER                                   # 45 deg lead-in on the bed side
    lead = Manifold.cylinder(SHAFT_CHAMFER + 0.01, r0, SHAFT_D / 2 - 0.01, 48).translate((0, 0, CRANK_Z0 - 0.01))
    return union([disc, hub, pin]) - union([dhole, lead])


SLOT = (PIVOT_D - CRANK_R - 0.2, PIVOT_D + CRANK_R + 0.2, PIN_R + 0.25)     # slot centre range, half width


@lru_cache(maxsize=None)
def tail():
    """Tail lever in the pivot frame (robot z): arm along +x to the crank, the tail rises behind.
    Printed lever down, tail fin up."""
    a0, a1, hw = SLOT
    arm = hull2(circle(0, 0, 6.0), circle(a1 + 3.0, 0, 5.5)) + hull2(circle(0, 0, 6.0), circle(-12.0, 0, 4.5))
    lever = extrude(arm, LEVER_Z0, LEVER_Z1)
    fin_cs = hull2(circle(-9.0, LEVER_Z1 + 1.0, 5.0), circle(-31.0, LEVER_Z1 + 30.0, 3.5))
    fin = extrude_y(fin_cs, -2.5, 2.5) ^ box(-60, 10, -10, 10, LEVER_Z0, 200)
    m = lever + fin
    cut = [cyl_z(0, 0, LEVER_Z0 - 1, LEVER_Z1 + 1, M3 / 2),
           extrude(hull2(circle(a0, 0, hw), circle(a1, 0, hw)), LEVER_Z0 - 1, LEVER_Z1 + 1)]
    return m - union(cut)


# ============================ HARDWARE (for tests and pictures) ============

def tt_motor():
    """TT gear motor lying flat under the roof, shaft up (robot frame). list of (name, Manifold)."""
    zc = WALL_H - TT_T / 2
    z0, z1 = WALL_H - TT_T, WALL_H
    xs = X_SHAFT
    gear = box(xs - TT_FRONT + 11.25, xs + (TT_LEN - TT_FRONT - 20), -TT_H / 2, TT_H / 2, z0, z1)
    gear = gear + cyl_z(xs - TT_FRONT + 11.25, 0, z0, z1, TT_H / 2)
    gear = gear ^ box(xs - TT_FRONT, xs + 100, -50, 50, -50, 100)
    for sy in (1, -1):
        gear = gear - cyl_z(xs + TT_HOLE_DX, sy * TT_HOLE_DY, z0 - 1, z1 + 1, 1.6, 24)
    boss = cyl_z(xs, 0, z1, z1 + 1.2, 4.2) + cyl_z(xs, 0, z0 - 1.2, z0, 4.2)
    cx0 = xs + (TT_LEN - TT_FRONT - 20)
    can = cyl_x(0, zc, cx0, cx0 + 18.5, 10.0, 40) ^ box(-200, 200, -7.6, 7.6, zc - 9.4, zc + 9.4)
    cap = cyl_x(0, zc, cx0 + 18.5, cx0 + 20.0, 9.0, 40) ^ box(-200, 200, -7.0, 7.0, zc - 8.6, zc + 8.6)
    shaft = cyl_z(xs, 0, z0 - TT_SHAFT_L, z1 + TT_SHAFT_L, 2.7, 24) ^ box(xs - SHAFT_FLAT / 2, xs + SHAFT_FLAT / 2,
                                                                         -5, 5, -100, 200)
    tabs = union([box(cx0 + 20, cx0 + 22.5, dy - 1.2, dy + 1.2, zc - 0.3, zc + 0.3) for dy in (-4.5, 4.5)])
    return [("gearbox", gear + boss), ("can", can + cap + tabs), ("shaft", shaft)]


def sr04_model():
    """HC-SR04 in the head frame, pins (and the Dupont plugs) pointing down."""
    pcb_l, pcb_h, pcb_t = SR04_PCB
    z0, z1 = SR04_Z0, SR04_Z0 + pcb_h
    sr = [box(SR04_X - pcb_t, SR04_X, -pcb_l / 2, pcb_l / 2, z0, z1),
          box(SR04_X - pcb_t - 3.0, SR04_X - pcb_t, -16, 16, z0 + 2, z1 - 2),          # back chips
          box(SR04_X, SR04_X + 4.0, -5.5, 5.5, z0 + 2, z0 + 7),                        # crystal
          box(SR04_X - 3.2, SR04_X, -5.1, 5.1, z0 - 17, z0 - 2)]                        # pins + plugs
    for sy in (1, -1):
        sr.append(cyl_x(sy * SR04_EYE_DY, EYE_Z, SR04_X, SR04_X + SR04_EYE_L, SR04_EYE_R))
    return union(sr)


@lru_cache(maxsize=None)
def hw_static():
    """Bought parts that do not move, in robot coordinates: list of (group, Manifold)."""
    H = []
    bx, by, bz = BATT
    H.append(("battery", box(BATT_X - bx / 2, BATT_X + bx / 2, -by / 2, by / 2, -bz, 0)))
    H.append(("buck", box(BUCK[0], BUCK[1], BUCK[2], BUCK[3], -6, 0)))
    bl, bw = BOARD
    z0 = FLOOR_T + PAD_H
    x0 = BOARD_CX - bl / 2
    brd = [box(x0, x0 + bl, -bw / 2, bw / 2, z0, z0 + 1.6),
           box(BOARD_CX - 22, BOARD_CX + 22, -9, 9, z0 + 1.6, z0 + 12.0)]          # Nano on its sockets
    for sy in (1, -1):                                                                # servo plugs (S V G rows)
        brd.append(box(x0 + 4, x0 + bl - 8, sy * (bw / 2 - 4) - 3.8, sy * (bw / 2 - 4) + 3.8, z0 + 1.6, z0 + 24.0))
    brd.append(box(x0 - 2, x0 + 12, -6, 6, z0 + 1.6, z0 + 12.6))                    # DC jack
    H.append(("board", union(brd)))
    sx, sy, lx, ly = SWITCH
    H.append(("switch", box(sx - lx / 2 + 0.3, sx + lx / 2 - 0.3, sy - ly / 2 + 0.3, sy + ly / 2 - 0.3, TOP - 17, TOP) +
              box(sx - lx / 2 - 1.5, sx + lx / 2 + 1.5, sy - ly / 2 - 1.5, sy + ly / 2 + 1.5, TOP, TOP + 2) +
              box(sx - 4, sx + 4, sy - 6, sy + 6, TOP + 2, TOP + 6)))
    x0h, x1h, y0h, y1h = HC05
    H.append(("hc05", box(x0h, x1h, y0h, y1h, WALL_H - 4.5, WALL_H) +
              box(x1h, x1h + 14, y0h + 2, y1h - 2, WALL_H - 3.5, WALL_H - 0.5)))
    bxz, byz, brz = BUZZER
    H.append(("buzzer", cyl_z(bxz, byz, FLOOR_T, FLOOR_T + 9, brz)))
    for n, m in drv8833():
        H.append((n, m))
    H.append(("cover_screws", union([cyl_z(x, y, WALL_H - 10, TOP, 1.5) + cyl_z(x, y, TOP, TOP + 2.0, 2.75)
                                     for x, y in POSTS])))
    for n, m in tt_motor():
        H.append((f"tt_{n}", m))
    xsc = X_SHAFT + TT_HOLE_DX
    scr = [cyl_z(xsc, sy_ * TT_HOLE_DY, WALL_H - TT_T - 2.4 - 1.8, TOP - 2.0, 1.45) +
           cyl_z(xsc, sy_ * TT_HOLE_DY, TOP - 2.0, TOP - 0.2, 2.75) for sy_ in (1, -1)]
    nuts = [cyl_z(xsc, sy_ * TT_HOLE_DY, WALL_H - TT_T - 2.4, WALL_H - TT_T, 3.1, 6) for sy_ in (1, -1)]
    H.append(("tt_screws", union(scr)))
    H.append(("tt_nuts", union(nuts)))
    H.append(("pivot_screw", cyl_z(X_PIVOT, 0, LEVER_Z1 - 10.0, LEVER_Z1, 1.45) +
              cyl_z(X_PIVOT, 0, LEVER_Z1, LEVER_Z1 + 2.0, 2.75)))
    H.append(("neckservo", apply(servo_body(), T_neck_servo())))
    for leg in LEGS:
        H.append((f"hipservo_{leg}", apply(servo_body(), T_hip_servo(leg))))
    return H


def drv8833():
    """The DRV8833 board (red, 2 x 6 header pins up) with its Dupont plugs, on 1 mm of foam tape."""
    x, y, w, d = DRV
    z0 = FLOOR_T + 1.0
    pcb = box(x - w / 2, x + w / 2, y - d / 2, y + d / 2, z0, z0 + 1.6) + \
        box(x - 3.0, x + 3.0, y - 2.5, y + 2.5, z0 + 1.6, z0 + 2.6)
    plugs = union([box(x - 7.6, x + 7.6, y + s * (d / 2 - 1.6) - 1.27, y + s * (d / 2 - 1.6) + 1.27,
                       z0 + 1.6, z0 + 4.1 + 14.0) for s in (-1, 1)])
    return [("drv", pcb), ("drv_plugs", plugs)]


def leg_assembly(leg, a1=None, k=None):
    """Moving parts of one leg in robot coordinates: dict name -> Manifold."""
    a1 = STAND[0] if a1 is None else a1
    k = STAND[1] if k is None else k
    Tt = T_thigh(leg, a1)
    Ts = T_shin(leg, a1, k)
    return {"hiphorn": apply(horn_model(0.0), Tt),
            "thigh": apply(thigh(), Tt),
            "kneeservo": apply(servo_body(), compose(Tt, T_KNEE_SERVO)),
            "kneehorn": apply(horn_model(0.0), Ts),
            "shin": apply(shin(), Ts)}


def foot_centre(leg, a1=None, k=None):
    a1 = STAND[0] if a1 is None else a1
    k = STAND[1] if k is None else k
    return pt(T_shin(leg, a1, k), (L2, 0, (SHIN_OUT - HORN_T - 0.2) / 2))


def foot_point(leg, a1=None, k=None):
    return foot_centre(leg, a1, k) - np.array([0, 0, FOOT_R])


def head_assembly(pan=0.0):
    T = T_head(pan)
    return {"head": apply(head(), T), "sr04": apply(sr04_model(), T),
            "neckhorn": apply(horn_model(180.0), T)}


def tail_assembly(phi=0.0):
    th = tail_angle(phi)
    return {"crank": apply(crank(), T_crank(phi)), "tail": apply(tail(), T_lever(th))}


# ============================ RENDERING ====================================

def mesh_arrays(m):
    mesh = m.to_mesh()
    return np.asarray(mesh.vert_properties)[:, :3].astype(np.float64), np.asarray(mesh.tri_verts)


LAST_VIEW = {}


def project(pts):
    """3D points -> pixel coordinates in the image written by the last render()."""
    v = LAST_VIEW
    p = np.atleast_2d(np.asarray(pts, float))
    x = (p @ v["r"]) * v["scale"] + v["off"][0]
    y = v["H"] - ((p @ v["u"]) * v["scale"] + v["off"][1])
    return np.stack([x, y], axis=-1)


def render(items, path, az=-35, el=28, W=1400, Hh=1000, bg=(244, 246, 250), fill=0.9, scale=None, centre=None,
           px_per_mm=None, margin=20):
    """items: list of (Manifold, rgb). Small z-buffer rasteriser -> PNG (no extra packages).
    scale (px/mm) and centre (3D point) fix the view; otherwise the picture is fitted.
    px_per_mm: draw to scale, the picture size follows the model (+ margin px). Returns (W, H)."""
    V, C = [], []
    for m, col in items:
        if m.is_empty():
            continue
        v, t = mesh_arrays(m)
        V.append(v[t])
        C.append(np.tile(np.array(col, float), (len(t), 1)))
    tri, col = np.concatenate(V), np.concatenate(C)
    a, e = math.radians(az), math.radians(el)
    d = np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])
    up = np.array([0, 0, 1.0]) if abs(el) < 89.5 else np.array([-math.cos(a), -math.sin(a), 0.0])
    r = np.cross(up, d)
    r /= np.linalg.norm(r)
    u = np.cross(d, r)
    P = np.stack([tri @ r, tri @ u, tri @ d], axis=-1)
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    light = np.array([0.35, -0.45, 0.82]) + d * 0.6
    light /= np.linalg.norm(light)
    shade = 0.35 + 0.55 * np.abs(n @ light) + 0.10 * np.abs(n @ d)
    mn, mx = P[..., :2].reshape(-1, 2).min(0), P[..., :2].reshape(-1, 2).max(0)
    if px_per_mm:
        scale = px_per_mm
        W, Hh = int(math.ceil((mx[0] - mn[0]) * scale + 2 * margin)), int(math.ceil((mx[1] - mn[1]) * scale + 2 * margin))
    if scale is None:
        scale = fill * min(W / (mx[0] - mn[0]), Hh / (mx[1] - mn[1]))
    mid = (mn + mx) / 2 if centre is None else np.array([np.dot(centre, r), np.dot(centre, u)])
    off = np.array([W, Hh]) / 2 - mid * scale
    LAST_VIEW.update(r=r, u=u, d=d, scale=scale, off=off, W=W, H=Hh)
    S = P.copy()
    S[..., 0] = P[..., 0] * scale + off[0]
    S[..., 1] = Hh - (P[..., 1] * scale + off[1])
    zbuf = np.full((Hh, W), -1e9)
    img = np.zeros((Hh, W, 3))
    img[:] = bg
    for i in np.argsort(-S[..., 2].mean(1)):
        (x0, y0, z0), (x1, y1, z1), (x2, y2, z2) = S[i]
        xmin, xmax = int(max(0, math.floor(min(x0, x1, x2)))), int(min(W - 1, math.ceil(max(x0, x1, x2))))
        ymin, ymax = int(max(0, math.floor(min(y0, y1, y2)))), int(min(Hh - 1, math.ceil(max(y0, y1, y2))))
        if xmax < xmin or ymax < ymin:
            continue
        den = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2)
        if abs(den) < 1e-9:
            continue
        X, Y = np.meshgrid(np.arange(xmin, xmax + 1) + 0.5, np.arange(ymin, ymax + 1) + 0.5)
        w0 = ((y1 - y2) * (X - x2) + (x2 - x1) * (Y - y2)) / den
        w1 = ((y2 - y0) * (X - x2) + (x0 - x2) * (Y - y2)) / den
        w2 = 1 - w0 - w1
        inside = (w0 >= -1e-6) & (w1 >= -1e-6) & (w2 >= -1e-6)
        if not inside.any():
            continue
        z = w0 * z0 + w1 * z1 + w2 * z2
        sub = zbuf[ymin:ymax + 1, xmin:xmax + 1]
        upd = inside & (z > sub)
        if upd.any():
            sub[upd] = z[upd]
            img[ymin:ymax + 1, xmin:xmax + 1][upd] = col[i] * shade[i]
    edge = np.zeros_like(zbuf, bool)
    for dy, dx in ((0, 1), (1, 0)):
        edge |= np.abs(zbuf - np.roll(np.roll(zbuf, dy, 0), dx, 1)) > 2.5
    img[edge] *= 0.35
    img = np.clip(img, 0, 255).astype(np.uint8)
    raw = b"".join(b"\x00" + img[y].tobytes() for y in range(Hh))

    def chunk(tag, data):
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)
    with open(path, "wb") as f:
        f.write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", W, Hh, 8, 2, 0, 0, 0)) +
                chunk(b"IDAT", zlib.compress(raw, 9)) + chunk(b"IEND", b""))
    print("  image", os.path.relpath(path, ROOT))
    return W, Hh


ORANGE, DARK, GREY, BLUE, BLACK, GREEN = (255, 120, 20), (55, 60, 72), (200, 205, 214), (40, 110, 200), \
    (35, 35, 38), (30, 140, 80)
YELLOW, SILVER, WHITE = (250, 200, 40), (190, 195, 200), (240, 240, 240)
HW_COL = {"battery": (60, 120, 200), "buck": GREEN, "board": (20, 90, 160), "switch": BLACK, "hc05": (30, 100, 190),
          "buzzer": BLACK, "cover_screws": GREY, "tt_gearbox": YELLOW, "tt_can": SILVER, "tt_shaft": WHITE,
          "tt_screws": GREY, "tt_nuts": GREY, "pivot_screw": GREY, "neckservo": BLUE,
          "drv": (190, 32, 38), "drv_plugs": BLACK}
PART_COL = {"chassis": DARK, "cover": ORANGE, "head": ORANGE, "thigh": DARK, "shin": ORANGE, "crank": DARK,
            "tail": ORANGE, "kneeservo": BLUE, "sr04": (30, 100, 190)}


def pose_dict(pose=None):
    """pose: None (standing) or dict leg -> (a1, k), plus optional 'pan' and 'phi'."""
    pose = dict(pose or {})
    for leg in LEGS:
        pose.setdefault(leg, STAND)
    pose.setdefault("pan", 0.0)
    pose.setdefault("phi", 0.0)
    return pose


def assembly_items(pose=None, cover_on=True, head_on=True, legs=True, hw_skip=()):
    p = pose_dict(pose)
    items = [(chassis(), DARK)]
    if cover_on:
        items.append((cover(), ORANGE))
        for n, m in tail_assembly(p["phi"]).items():
            items.append((m, PART_COL[n]))
    for g, m in hw_static():
        if g in hw_skip or (not cover_on and g in ("switch", "hc05", "cover_screws", "tt_gearbox", "tt_can",
                                                   "tt_shaft", "tt_screws", "tt_nuts", "pivot_screw",
                                                   "neckservo")):
            continue
        items.append((m, HW_COL.get(g, BLUE)))
    if head_on and cover_on:
        for n, m in head_assembly(p["pan"]).items():
            items.append((m, PART_COL.get(n, WHITE)))
    if legs:
        for leg in LEGS:
            a1, k = p[leg]
            for n, m in leg_assembly(leg, a1, k).items():
                items.append((m, PART_COL.get(n, WHITE)))
    return items


def feet_pose(feet, pan=0.0, phi=0.0):
    """feet: dict leg -> (x, h): foot centre x forward of the hip, h below the hip axis."""
    p = {leg: ik(*feet[leg]) for leg in feet}
    p["pan"], p["phi"] = pan, phi
    return p


def ground(items, z=None, size=(300, 220)):
    z = Z_GROUND if z is None else z
    return [(box(-size[0] / 2, size[0] / 2, -size[1] / 2, size[1] / 2, z - 2, z), (215, 222, 230))] + items


def main():
    os.makedirs(STL_DIR, exist_ok=True)
    os.makedirs(IMG_DIR, exist_ok=True)
    print("Parts (print orientation):")
    save_stl(chassis(), "01_chassis.stl")
    save_stl(cover().translate((0, 0, -WALL_H)), "02_cover.stl")
    hd = head().rotate((0, 90, 0))           # face (+x) down on the bed
    save_stl(hd.translate((0, 0, -hd.bounding_box()[2])), "03_head_face_down.stl")
    save_stl(flip_z(thigh()), "04_thigh_x4.stl")
    save_stl(flip_z(shin()), "05_shin_x4.stl")
    save_stl(crank().translate((0, 0, -CRANK_Z0)), "06_crank.stl")
    save_stl(tail().translate((0, 0, -LEVER_Z0)), "07_tail.stl")
    print(f"Standing: thigh {STAND[0]:.1f} deg, knee bend {STAND[1]:.1f} deg; hip axis {STAND_H:.0f} mm above the "
          f"ground, {-BATT[2] - Z_GROUND:.0f} mm under the battery")
    print("Pictures:")
    render(ground(assembly_items()), os.path.join(IMG_DIR, "dog_iso.png"), az=-35, el=24)
    render(ground(assembly_items()), os.path.join(IMG_DIR, "dog_front.png"), az=0, el=10)
    render(ground(assembly_items()), os.path.join(IMG_DIR, "dog_side.png"), az=-90, el=4)
    render(assembly_items(cover_on=False), os.path.join(IMG_DIR, "dog_inside.png"), az=-140, el=40)
    walk = feet_pose({"FL": (22, 74), "RR": (22, 74), "FR": (-8, 54), "RL": (-8, 54)}, pan=25, phi=90)
    render(ground(assembly_items(walk)), os.path.join(IMG_DIR, "dog_walking.png"), az=-60, el=18)
    sit = feet_pose({"FL": (8, 74), "FR": (8, 74), "RL": (-4, 44), "RR": (-4, 44)}, pan=-20)
    pitch = math.degrees(math.atan2(74 - 44, 2 * HIP_X))          # nose up so all four feet touch
    tilted = [(m.rotate((0, -pitch, 0)), c) for m, c in assembly_items(sit)]
    zmin = min(m.bounding_box()[2] for m, c in tilted)
    render(ground(tilted, z=zmin), os.path.join(IMG_DIR, "dog_sitting.png"), az=-70, el=10)
    render(assembly_items(), os.path.join(IMG_DIR, "dog_top.png"), az=-90, el=90)


if __name__ == "__main__":
    main()
