#!/usr/bin/env python3
"""NAFSAN DOG R1 - fit and collision tests. Run after changing any parameter:

    python check_fit.py            (also writes check_fit_report.txt)

1. Every printed part is one solid piece.
2. Every bought part fits its printed part: hip servos in the chassis walls, knee servos in the thighs,
   the neck servo in the cover, horns in their pockets (not too tight, locked against turning), the
   ear screws line up with solid pilot holes, the horn screws can be reached with a screwdriver,
   the cover lines up with the chassis, the TT motor, its screws, crank and tail fit, the HC-SR04
   slides into the head and is held there.
3. Nothing collides in the assembled robot (tested with 3 sizes of Nano expansion board).
4. Motion: every leg through its whole firmware range, legs on the same side against each other,
   the head through its whole pan range, the tail through a full turn of the crank.
5. Standing and walking: feet on the ground, body clearance, the gait and all the tricks in the
   sketch stay inside the tested joint range, and the sketch uses the same numbers as the model.
"""
import io
import itertools
import math
import os
import re
import sys
from functools import lru_cache

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import dog_generator as g          # noqa: E402
import lego                        # noqa: E402

TOL = 0.5                           # mm3 of overlap that counts as "touching"
# joint envelope - must match the limits in the Arduino sketch (checked in part 5)
HIP_RANGE = (-85.0, 30.0)           # thigh angle from straight down (+ = forward): HIP_MIN / HIP_MAX
REAR_HIP_MAX = -10.0                # rear thighs never swing further forward than this
KNEE_RANGE = (20.0, 160.0)          # knee bend (0 = straight leg): KNEE_MIN / KNEE_MAX
SHIN_RANGE = (0.0, 150.0)           # shin angle from straight down = thigh + knee: SHIN_MIN / SHIN_MAX
REAR_SHIN_MAX = 70.0                # rear shins never point further forward than this
PAN_RANGE = (-70.0, 70.0)           # neck: PAN_MIN / PAN_MAX
SKETCH = os.path.join(g.ROOT, "Arduino", "NafsanDogR1", "NafsanDogR1.ino")
RESULTS = []
OUT = io.StringIO()


def say(s):
    print(s)
    OUT.write(s + "\n")


def report(label, good, detail=""):
    RESULTS.append(bool(good))
    say(f"  {'OK  ' if good else 'FAIL'} {label}{('  ' + detail) if detail else ''}")


def vol(a, b):
    return (a ^ b).volume()


def along(p, axis, t0, t1, r, seg=32):
    """Cylinder of radius r along the unit vector axis, from p + t0*axis to p + t1*axis."""
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    z = np.array([0, 0, 1.0])
    v = np.cross(z, axis)
    s, c = np.linalg.norm(v), float(np.dot(z, axis))
    if s < 1e-9:
        R = np.eye(3) if c > 0 else np.diag([1, -1, -1.0])
    else:
        k = v / s
        K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
        R = np.eye(3) + s * K + (1 - c) * K @ K
    m = g.Manifold.cylinder(t1 - t0, r, r, seg).translate((0, 0, t0))
    return g.apply(m, (R, np.asarray(p, float)))


def pilot_ok(part, p, axis, t0, t1, r=None):
    """A screw pilot hole of radius r along axis through p: empty core, solid plastic all round it
    (where the screw cuts its thread)."""
    r = g.PILOT / 2 if r is None else r
    core = along(p, axis, t0, t1, r - 0.3)
    ring = along(p, axis, t0, t1, r + 1.0) - along(p, axis, t0, t1, r + 0.1)
    return vol(core, part) < 0.01 and vol(ring, part) / ring.volume() > 0.95


# ---------------------------------------------------------------- 1. parts
def parts_check():
    for name, m in (("chassis", g.chassis()), ("cover", g.cover()), ("head", g.head()), ("thigh", g.thigh()),
                    ("shin", g.shin()), ("crank", g.crank()), ("tail", g.tail())):
        n = len(m.decompose())
        report(f"{name:8s} is one solid piece", n == 1, f"{m.volume() / 1000:.1f} cm3, {n} piece(s)")


# ---------------------------------------------------------------- 2. fits
def servo_no_screws(cable=True):
    """Servo without its screws. The cable is flexible: it is threaded through first when the servo is
    pushed in, so the insertion tests leave it out."""
    return g.union([m for n, m in g.sg90() if n != "screws" and (cable or n != "cable")])


def servo_fit_checks():
    ch = g.chassis()
    sv = servo_no_screws()
    svi = servo_no_screws(cable=False)
    case = g.union([m for n, m in g.sg90() if n == "case"])
    flange = g.union([m for n, m in g.sg90() if n == "flange"])
    for leg in g.LEGS:
        T = g.T_hip_servo(leg)
        s = g.HIPS[leg][1]
        v = vol(g.apply(sv, T), ch)
        report(f"hip servo {leg} fits its window in the side wall", v < TOL, f"overlap {v:.2f} mm3")
        hit = max(vol(g.apply(svi, T).translate((0, s * d, 0)), ch) for d in np.arange(0.5, 26, 1.0))
        report(f"hip servo {leg} can be pushed in from outside", hit < TOL, f"max overlap {hit:.2f} mm3")
        gap = g.apply(case, T).min_gap(ch, 2.0)
        rest = vol(g.apply(flange, T).translate((0, -s * 0.3, 0)), ch)
        report(f"hip servo {leg}: case clear of the window, ears rest on the wall", gap >= 0.2 and rest > 5,
               f"gap {gap:.2f} mm")
        good = all(pilot_ok(ch, g.pt(T, (x, 0, g.FL_Z)), (0, -s, 0), 0.3, g.WALL_T - 0.3) for x in g.FL_HOLES)
        report(f"hip servo {leg}: both ear screws hit solid pilot holes", good)

    th = g.thigh()
    ks = g.apply(sv, g.T_KNEE_SERVO)
    report("knee servo fits the thigh window", vol(ks, th) < TOL, f"overlap {vol(ks, th):.2f} mm3")
    hit = max(vol(g.apply(svi, g.T_KNEE_SERVO).translate((0, 0, d)), th) for d in np.arange(0.5, 26, 1.0))
    report("knee servo can be pushed in from the outer side", hit < TOL, f"max overlap {hit:.2f} mm3")
    rest = vol(g.apply(flange, g.T_KNEE_SERVO).translate((0, 0, -0.3)), th)
    report("knee servo ears rest on the thigh", rest > 5, f"{rest:.1f} mm3 contact")
    good = all(pilot_ok(th, (g.L1 + x, 0, g.THIGH_OUT), (0, 0, -1), 0.5, g.THIGH_OUT + g.HORN_T + 0.2 - 0.5)
               for x in g.FL_HOLES)
    report("knee servo: both ear screws hit solid pilot holes", good)

    cv = g.cover()
    ns = g.apply(sv, g.T_neck_servo())
    report("neck servo fits the cover window", vol(ns, cv) < TOL, f"overlap {vol(ns, cv):.2f} mm3")
    hit = max(vol(g.apply(svi, g.T_neck_servo()).translate((0, 0, d)), cv) for d in np.arange(0.5, 26, 1.0))
    report("neck servo can be lowered in from above", hit < TOL, f"max overlap {hit:.2f} mm3")
    good = all(pilot_ok(cv, (g.X_NECK + x, 0, g.TOP), (0, 0, -1), 0.5, g.ROOF_T - 0.5) for x in g.FL_HOLES)
    report("neck servo: both ear screws hit solid pilot holes", good)


def horn_checks():
    horn = g.horn_model(0.0)
    for name, part in (("hip horn in the thigh", g.thigh()), ("knee horn in the shin", g.shin())):
        v = vol(horn, part)
        report(f"{name}: fits its pocket", v < TOL, f"overlap {v:.2f} mm3")
        loose = min(vol(horn.translate(d), part) for d in ((0.45, 0, 0), (-0.45, 0, 0), (0, 0.45, 0), (0, -0.45, 0)))
        rot = min(vol(horn.rotate((0, 0, a)), part) for a in (7, -7))
        report(f"{name}: no more than 0.45 mm play, locked against turning", loose > 0.05 and rot > 1.0,
               f"turning 7 deg -> {rot:.1f} mm3")
    hh = g.horn_model(180.0)
    hd = g.head()
    v = vol(hh, hd)
    rot = min(vol(hh.rotate((0, 0, a)), hd) for a in (7, -7))
    report("neck horn fits the head pocket and is locked", v < TOL and rot > 1.0, f"overlap {v:.2f}, turn {rot:.1f} mm3")
    # screwdriver access (3.2 mm shaft, 40 mm long)
    A = g.leg_assembly("FL", 0.0, 90.0)                       # calibration pose: the horns are fitted here
    Tt = g.T_thigh("FL", 0.0)
    drv = g.apply(g.cyl_z(0, 0, g.THIGH_OUT + 0.3, g.THIGH_OUT + 45, 1.6), Tt)
    others = g.union([A[k] for k in ("thigh", "kneeservo", "kneehorn", "shin")])
    report("hip horn screw reachable from outside (leg in calibration pose)", vol(drv, others) < TOL)
    Ts = g.T_shin("FL", 0.0, 90.0)
    drv = g.apply(g.cyl_z(0, 0, g.SHIN_OUT + 0.3, g.SHIN_OUT + 45, 1.6), Ts)
    report("knee horn screw reachable from outside", vol(drv, g.union(list(A.values()))) < TOL)
    H = g.head_assembly(0.0)
    drv = g.apply(g.cyl_z(0, 0, g.CHIN_T - 1.8 + 0.3, 90, 1.6), g.T_head(0.0))
    report("neck horn screw reachable through the hole in the top of the head",
           vol(drv, H["head"] + H["sr04"]) < TOL)


def cover_checks():
    ch, cv = g.chassis(), g.cover()
    report("cover sits on the chassis", vol(ch, cv) < TOL)
    for x, y in g.POSTS:
        a = pilot_ok(ch, (x, y, g.WALL_H), (0, 0, -1), 0.5, 9.0, g.M3_TAP / 2)
        b = vol(g.cyl_z(x, y, g.WALL_H - 1, g.TOP + 1, 1.5), cv) < 0.01
        report(f"cover screw ({x:+.0f}, {y:+.0f}): clearance hole over a solid tapped post", a and b)


def motor_checks():
    cv = g.cover()
    tt = dict(g.tt_motor())
    body = tt["gearbox"] + tt["can"]
    report("TT motor fits under the roof", vol(body, cv) < TOL, f"overlap {vol(body, cv):.2f} mm3")
    sh_cl = tt["shaft"].min_gap(cv, 3.0)
    report("TT shaft passes the roof hole with clearance", vol(tt["shaft"], cv) < 0.01, f"gap {sh_cl:.2f} mm")
    scr = dict(g.hw_static())["tt_screws"]
    report("motor screws pass the roof holes and the motor holes", vol(scr, cv) < 0.01 and vol(scr, body) < 0.01)
    cr = g.apply(g.crank(), g.T_crank(0.0))
    report("crank fits the D-shaft", vol(cr, tt["shaft"]) < 0.01)
    turned = g.apply(tt["shaft"].translate((-g.X_SHAFT, 0, 0)), g.T_crank(12.0))
    turn = vol(cr, turned)
    report("crank is locked on the shaft flats (shaft turned 12 deg hits)", turn > 0.5, f"{turn:.2f} mm3")
    engage = g.SHAFT_TOP - g.CRANK_Z0
    report("crank grips enough of the shaft", engage >= 5.5, f"{engage:.1f} mm")
    worst = min(g.apply(g.crank(), g.T_crank(p)).min_gap(cv, 2.0) for p in range(0, 360, 30))
    report("crank turns clear of the roof recess", worst >= 0.3, f"gap {worst:.2f} mm")


def tail_checks():
    cv = g.cover()
    tl = g.tail()
    worst_in, worst_free, worst_clear = 0.0, 1e9, 1e9
    amp = 0.0
    for phi in range(0, 360, 10):
        A = g.tail_assembly(phi)
        th = g.tail_angle(phi)
        amp = max(amp, abs(th))
        worst_in = max(worst_in, vol(A["crank"], A["tail"]))
        # the pin is held by the slot: moving the tail 0.6 mm sideways at the pin makes them touch
        side = g.apply(tl, g.T_lever(th + math.degrees(0.6 / g.math.hypot(*(
            g.pt(g.T_crank(phi), (g.CRANK_R, 0, 0))[:2] - np.array([g.X_PIVOT, 0]))))))
        worst_free = min(worst_free, vol(A["crank"], side))
        worst_clear = min(worst_clear, A["tail"].min_gap(cv, 3.0))
    report("crank pin runs in the tail slot for a full turn", worst_in < TOL, f"worst overlap {worst_in:.2f} mm3")
    report("the slot drives the tail (0.6 mm of play at most)", worst_free > 0.05, f"min {worst_free:.2f} mm3")
    report("tail lever clears the roof and the pivot boss", worst_clear >= 0.15, f"gap {worst_clear:.2f} mm")
    report("tail wags far enough", amp >= 15.0, f"+-{amp:.1f} deg")
    scr = dict(g.hw_static())["pivot_screw"]
    worst = max(vol(scr, g.apply(tl, g.T_lever(t))) for t in np.linspace(-amp, amp, 9))
    report("tail turns freely on the pivot screw", worst < 0.01)
    eng = g.LEVER_Z1 - 10.0
    report("pivot screw (M3 x 10) grips the boss", g.LEVER_Z0 - 0.2 - eng >= 5.0, f"{g.LEVER_Z0 - 0.2 - eng:.1f} mm")


def head_checks():
    hd = g.head()
    sr = g.sr04_model()
    worst = max(vol(sr.translate((-d, 0, 0)), hd) for d in np.arange(0.0, 45.0, 0.5))
    report("HC-SR04 (with plugs) slides into the head from behind", worst < TOL, f"max overlap {worst:.2f} mm3")
    stop = vol(sr.translate((0.5, 0, 0)), hd)
    report("HC-SR04 stops against the 4 pads (0.5 mm further hits)", stop > 0.3, f"{stop:.2f} mm3")
    held = min(vol(sr.translate(d), hd) for d in ((0, 0.8, 0), (0, -0.8, 0), (0, 0, 0.8), (0, 0, -0.8)))
    report("HC-SR04 is held sideways and up/down (0.8 mm any way hits)", held > 0.3, f"min {held:.2f} mm3")
    out = sr.bounding_box()[3] - g.HEAD_XF
    report("eyes stick out of the face", 1.0 < out < 8.0, f"{out:.1f} mm")
    x1 = g.SR04_X - g.SR04_PCB[2] - 3.0
    tie = g.box(x1 - 1.3, x1, -27.0, 27.0, g.EYE_Z - 2.4, g.EYE_Z + 2.4)
    report("zip tie passes through both side slots", vol(tie, hd) < 0.01)
    report("zip tie presses on the back of the board", vol(tie.translate((0.2, 0, 0)), sr) > 0.05)


# ---------------------------------------------------------------- 3. static collisions
EXPECTED = {("chassis", "cover_screws"): "the screws cut their thread in the posts",
            ("cover", "cover_screws"): "the screws pass the cover holes",
            ("cover", "pivot_screw"): "the pivot screw cuts its thread in the boss",
            ("tt_gearbox", "tt_shaft"): "shaft belongs to the motor",
            ("tt_can", "tt_gearbox"): "parts of the motor",
            ("tt_screws", "tt_nuts"): "nuts on the screws",
            ("switch", "cover"): "the switch clips into the roof hole (its rim lies on the roof)",
            ("drv", "drv_plugs"): "the plugs sit on the board's pins"}


def static_groups(pan=0.0, phi=0.0):
    G = {"chassis": g.chassis(), "cover": g.cover()}
    for k, m in g.hw_static():
        G[k] = m
    for k, m in g.head_assembly(pan).items():
        G[k] = m
    for k, m in g.tail_assembly(phi).items():
        G[k] = m
    return G


def static_check():
    for size in ((60.0, 56.0), (69.0, 54.0), (53.0, 42.0)):
        g.BOARD = size
        g.hw_static.cache_clear()
        G = static_groups()
        bad = 0
        for a, b in itertools.combinations(G, 2):
            if (a, b) in EXPECTED or (b, a) in EXPECTED:
                continue
            if {a, b} <= {"head", "sr04", "neckhorn"} or {a, b} <= {"neckservo", "neckhorn"}:
                continue
            v = vol(G[a], G[b])
            if v > TOL:
                bad += 1
                say(f"       clash {a} x {b}: {v:.1f} mm3")
        tag = f"{size[0]:.0f} x {size[1]:.0f} mm board"
        report(f"assembled robot ({tag}): no clashes between body, cover, servos, motor, battery, boards, screws",
               bad == 0)
        gap = min(G["board"].min_gap(G[k], 10) for k in ("tt_gearbox", "tt_nuts", "tt_screws", "switch", "hc05"))
        report(f"board clears the parts hanging under the roof ({tag})", gap >= 1.5, f"{gap:.1f} mm")
        drv = G["drv"] + G["drv_plugs"]
        gap = min(drv.min_gap(G[k], 10) for k in G if not k.startswith("drv") and k != "chassis")
        report(f"DRV8833 and its plugs clear the board, buzzer, hip servos and tail motor ({tag})", gap >= 0.8,
               f"{gap:.1f} mm")
    g.BOARD = (60.0, 56.0)
    g.hw_static.cache_clear()
    G = static_groups()
    sw = G["switch"]
    report("switch sits in the roof hole (only its rim touches the roof)", vol(sw - g.box(-200, 200, -200, 200,
                                                                                         g.TOP, 300), G["cover"]) < 0.01)


# ---------------------------------------------------------------- 4. motion
def envelope(leg):
    """(hip range, shin range) of one leg, as the sketch limits it."""
    rear = leg in ("RL", "RR")
    return ((HIP_RANGE[0], REAR_HIP_MAX if rear else HIP_RANGE[1]),
            (SHIN_RANGE[0], REAR_SHIN_MAX if rear else SHIN_RANGE[1]))


def in_envelope(leg, a1, k, eps=1e-6):
    (h0, h1), (s0, s1) = envelope(leg)
    return (h0 - eps <= a1 <= h1 + eps and KNEE_RANGE[0] - eps <= k <= KNEE_RANGE[1] + eps
            and s0 - eps <= a1 + k <= s1 + eps)


def joint_grid(leg, n=7):
    """Sample poses covering the whole envelope of a leg, including all its edges and corners."""
    (h0, h1), (s0, s1) = envelope(leg)
    out = set()
    for a1 in np.linspace(h0, h1, n):
        for k in list(np.linspace(KNEE_RANGE[0], KNEE_RANGE[1], n)) + [s0 - a1, s1 - a1]:
            if in_envelope(leg, a1, k):
                out.add((round(float(a1), 2), round(float(k), 2)))
    return sorted(out)


@lru_cache(maxsize=None)
def leg_union(leg, a1, k):
    return g.union(list(g.leg_assembly(leg, a1, k).values()))


def motion_check():
    G = static_groups()
    body = g.union([m for k, m in G.items() if not k.startswith("hipservo_")])
    hips = {k[9:]: m for k, m in G.items() if k.startswith("hipservo_")}
    for leg in g.LEGS:
        other_hips = g.union([m for k, m in hips.items() if k != leg])
        own = hips[leg]
        worst, where = 0.0, ""
        grid = joint_grid(leg, 9)
        for a1, k in grid:
            A = g.leg_assembly(leg, a1, k)
            moving = g.union(list(A.values()))
            v = vol(moving, body) + vol(moving, other_hips)
            v += vol(g.union([A["thigh"], A["kneeservo"], A["kneehorn"], A["shin"]]), own)
            v += vol(A["shin"], A["kneeservo"]) + vol(A["shin"], A["thigh"])
            if v > worst:
                worst, where = v, f"thigh {a1:+.0f} knee {k:.0f}"
        report(f"leg {leg}: whole range ({len(grid)} poses) clear of the body, its own servos and parts",
               worst < TOL, f"worst {worst:.2f} mm3 {where}")
    for a, b in (("FL", "RL"), ("FR", "RR"), ("FL", "FR"), ("RL", "RR")):
        worst, where = 0.0, ""
        ga, gb = joint_grid(a, 7), joint_grid(b, 7)
        for pa in ga:
            A = leg_union(a, *pa)
            for pb in gb:
                v = vol(A, leg_union(b, *pb))
                if v > worst:
                    worst, where = v, f"{a} {pa[0]:+.0f}/{pa[1]:.0f}, {b} {pb[0]:+.0f}/{pb[1]:.0f}"
        report(f"legs {a} and {b} never touch ({len(ga)} x {len(gb)} pose combinations)", worst < TOL,
               f"worst {worst:.2f} mm3 {where}")
    # head
    still = g.union([m for k, m in G.items() if k not in ("head", "sr04", "neckhorn", "neckservo")])
    worst = 0.0
    for pan in np.arange(PAN_RANGE[0], PAN_RANGE[1] + 0.1, 10.0):
        H = g.head_assembly(pan)
        worst = max(worst, vol(H["head"] + H["sr04"], still + G["neckservo"]))
    report(f"head turns {PAN_RANGE[0]:+.0f}..{PAN_RANGE[1]:+.0f} deg without touching anything", worst < TOL,
           f"worst {worst:.2f} mm3")
    # tail against everything else (head at both ends of its range)
    rest = g.union([m for k, m in G.items() if k not in ("crank", "tail", "pivot_screw", "cover", "tt_shaft")])
    worst = 0.0
    for phi in range(0, 360, 15):
        A = g.tail_assembly(phi)
        worst = max(worst, vol(A["tail"] + A["crank"], rest))
        for pan in PAN_RANGE:
            H = g.head_assembly(pan)
            worst = max(worst, vol(A["tail"], H["head"]))
    report("tail wags without touching the body, head, screws or switch", worst < TOL, f"worst {worst:.2f} mm3")


def lego_check():
    """A 2 x 4 brick (16 x 32 x 9.6 mm) on the roof studs and in the sockets under the body, and a
    1 x 2 brick on the front / back studs, against everything that moves (bricks fit LEGO(R) bricks)."""
    P, B = g.LEGO_PITCH, lego.BRICK_H
    ch, cv = g.chassis(), g.cover()
    for name, pts in (("roof studs", g.STUDS_TOP), ("under sockets", g.SOCKETS_UNDER)):
        d = sorted(math.dist(a, b) for a in pts for b in pts if a != b)
        report(f"{name}: 8 points (2 x 4) on the 8 mm brick grid", len(pts) == 8 and abs(d[0] - P) < 1e-6)
    stud = g.lego_stud()
    bb = stud.bounding_box()
    report("studs are brick size", abs((bb[3] - bb[0]) - g.STUD_D) < 0.05 and abs(bb[5] - g.STUD_H) < 1e-6,
           f"{bb[3] - bb[0]:.2f} x {bb[5]:.1f} mm")
    rx, ry, rr = g.ROOF_MOUNT
    ux, uy, ur = g.UNDER_MOUNT
    f_top = lego.seat(cv, rx, ry, g.TOP, rr, up=True)
    f_low = lego.seat(ch + lego.sockets(ux, uy, 0.0, ur), ux, uy, 0.0, ur, up=False)
    report("roof under the 2 x 4 studs is flat and solid (no honeycomb, text or holes)", f_top > 0.999,
           f"{f_top * 100:.1f} %")
    report("floor over the 2 x 4 sockets is solid (sockets are blind holes)", f_low > 0.999, f"{f_low * 100:.1f} %")
    h, r = g.STUD_H + 0.1, 2.5                    # a brick is hollow underneath: room for the studs
    ys = (-P / 2, P / 2)
    bricks = {
        "roof": lego.brick_on_top(rx, ry, g.TOP, rr),
        "front": g.box(g.BODY_X, g.BODY_X + B, -P, P, g.STUD_END_Z - P / 2, g.STUD_END_Z + P / 2)
        - g.union([g.cyl_x(y, g.STUD_END_Z, g.BODY_X - 0.1, g.BODY_X + h, r) for y in ys]),
        "back": g.box(-g.BODY_X - B, -g.BODY_X, -P, P, g.STUD_END_Z - P / 2, g.STUD_END_Z + P / 2)
        - g.union([g.cyl_x(y, g.STUD_END_Z, -g.BODY_X - h, -g.BODY_X + 0.1, r) for y in ys]),
        "under": lego.brick_below(ux, uy, 0.0, ur),
    }
    for name, brick in bricks.items():
        part = cv if name == "roof" else ch
        report(f"brick on the {name} {'sockets' if name == 'under' else 'studs'} sits flat on the body",
               vol(brick, part) < TOL)
    G = static_groups()
    fixed = g.union([m for k, m in G.items() if k not in ("chassis", "cover", "head", "sr04", "neckhorn",
                                                         "crank", "tail", "tt_shaft")])
    for name, brick in bricks.items():
        worst = vol(brick, fixed)
        for pan in np.arange(PAN_RANGE[0], PAN_RANGE[1] + 0.1, 15.0):
            H = g.head_assembly(pan)
            worst = max(worst, vol(brick, H["head"] + H["sr04"]))
        for phi in range(0, 360, 30):
            A = g.tail_assembly(phi)
            worst = max(worst, vol(brick, A["tail"] + A["crank"]))
        for leg in g.LEGS:
            for a1, k in joint_grid(leg, 7):
                worst = max(worst, vol(brick, leg_union(leg, a1, k)))
        report(f"brick on the {name}: clear of the battery, head, tail and legs (whole range)",
               worst < TOL, f"worst {worst:.2f} mm3")


# ---------------------------------------------------------------- 5. standing and walking
def sketch_values():
    txt = open(SKETCH, encoding="utf-8").read()

    def f(name):
        m = re.search(rf"\b{name}\s*=\s*(-?[\d.]+)", txt)
        return float(m.group(1)) if m else None
    return f, txt


def stand_check():
    feet = [g.foot_point(l)[2] for l in g.LEGS]
    report("all 4 feet on the ground in the standing pose", max(abs(z - g.Z_GROUND) for z in feet) < 0.05,
           f"foot z = {feet[0]:.2f}")
    G = static_groups()
    low = min(m.bounding_box()[2] for m in G.values())
    for leg in g.LEGS:
        A = g.leg_assembly(leg)
        low = min(low, min(m.bounding_box()[2] for k, m in A.items() if k != "shin"))
    report("battery, body and knees clear the ground when standing", low - g.Z_GROUND >= 25, f"{low - g.Z_GROUND:.1f} mm")
    xs = [g.foot_centre(l)[0] - g.HIPS[l][0] for l in g.LEGS]
    report("feet straight under the hips", max(abs(x) for x in xs) < 0.05)

    if not os.path.exists(SKETCH):
        report("Arduino sketch found", False, SKETCH)
        return
    f, txt = sketch_values()
    for name, val in (("L1", g.L1), ("L2", g.L2), ("STAND_H", g.STAND_H - g.FOOT_R),
                      ("HIP_MIN", HIP_RANGE[0]), ("HIP_MAX", HIP_RANGE[1]), ("REAR_HIP_MAX", REAR_HIP_MAX),
                      ("KNEE_MIN", KNEE_RANGE[0]), ("KNEE_MAX", KNEE_RANGE[1]), ("SHIN_MIN", SHIN_RANGE[0]),
                      ("SHIN_MAX", SHIN_RANGE[1]), ("REAR_SHIN_MAX", REAR_SHIN_MAX),
                      ("PAN_MIN", PAN_RANGE[0]), ("PAN_MAX", PAN_RANGE[1])):
        report(f"sketch {name} = {val:g} (same as the model)", f(name) is not None and abs(f(name) - val) < 1e-6,
               f"sketch has {f(name)}")
    # gait: the same foot path as gaitPose() in the sketch, at every body height and the largest stride
    smax, lift = f("STRIDE_MAX"), f("LIFT")
    hs = np.linspace(f("STAND_H") + f("HEIGHT_MIN"), f("STAND_H") + f("HEIGHT_MAX"), 5)
    path = []
    for h in hs:
        for a in (-smax, smax):
            for sv in np.linspace(0, 1, 21):
                sm = 0.5 - 0.5 * math.cos(math.pi * sv)
                path.append((-a + 2 * a * sm, h - lift * math.sin(math.pi * sv)))      # swing
                path.append((a - 2 * a * sv, h))                                       # stance
    for leg in ("FL", "RL"):
        c = f("REAR_X") if leg[0] == "R" else 0.0                                     # step centre
        js = [g.ik(x + c, h) for x, h in path]
        ok = all(in_envelope(leg, a1, k) for a1, k in js)
        report(f"walking gait ({leg[0]} legs: stride up to +-{smax:g} mm, lift {lift:g} mm, every body height) "
               f"inside the tested range", ok,
               f"thigh {min(j[0] for j in js):+.0f}..{max(j[0] for j in js):+.0f}, "
               f"knee {min(j[1] for j in js):.0f}..{max(j[1] for j in js):.0f}")
    reach = max(math.hypot(x + c, h) for x, h in path for c in (0.0, f("REAR_X")))
    report("feet never asked to reach further than the leg can", reach < g.L1 + g.L2 - 1.0, f"{reach:.1f} mm")
    # key-frame tricks in the sketch: {{x FL, FR, RL, RR}, {h FL, FR, RL, RR}, ...}
    frames = re.findall(r"\{\{\s*(-?\d+),\s*(-?\d+),\s*(-?\d+),\s*(-?\d+)\s*\},\s*\{\s*(\d+),\s*(\d+),\s*(\d+),"
                        r"\s*(\d+)\s*\}", txt)
    bad = []
    for fr in frames:
        v = list(map(int, fr))
        for i, leg in enumerate(g.LEGS):
            a1, k = g.ik(v[i], v[4 + i])
            if not in_envelope(leg, a1, k) or math.hypot(v[i], v[4 + i]) > g.L1 + g.L2 - 1.0:
                bad.append((leg, v[i], v[4 + i], round(a1), round(k)))
    report(f"all {len(frames)} trick key-frames (sit, lie, paw, bow, dance ...) inside the tested range",
           len(frames) > 20 and not bad, f"outside: {bad[:4]}" if bad else "")

    def frame_of(name, idx):
        m = re.search(name + r"\[\] PROGMEM = \{(.*?)\n\};", txt, re.S)
        rows = re.findall(r"\{\{([^}]*)\},\s*\{([^}]*)\}", m.group(1))
        xs, hs_ = rows[idx]
        xs, hs_ = [int(t) for t in xs.split(",")], [int(t) for t in hs_.split(",")]
        return {leg: g.ik(xs[i], hs_[i]) for i, leg in enumerate(g.LEGS)}

    def pitch_and_low(pose):
        """Body pitch (deg, + = nose up) with all 4 feet on the floor, and the lowest body point."""
        zf = np.mean([g.foot_point(l, *pose[l])[2] for l in ("FL", "FR")])
        zr = np.mean([g.foot_point(l, *pose[l])[2] for l in ("RL", "RR")])
        p = math.atan2(zr - zf, 2 * g.HIP_X)
        R = np.array([[math.cos(p), 0, -math.sin(p)], [0, 1, 0], [math.sin(p), 0, math.cos(p)]])
        feet = [R @ g.foot_point(l, *pose[l]) for l in g.LEGS]
        floor = min(q[2] for q in feet)
        body = [(-g.BODY_X, 0, 0), (g.BODY_X, 0, 0), (g.BATT_X - g.BATT[0] / 2, 0, -g.BATT[2]),
                (g.BATT_X + g.BATT[0] / 2, 0, -g.BATT[2])]
        low = min((R @ np.array(q, float))[2] for q in body) - floor
        return math.degrees(p), low
    sp, slow = pitch_and_low(frame_of("SIT", 1))
    report("sitting: the body tilts nose-up and the rear stays off the floor", 8 <= sp <= 30 and slow > 0,
           f"{sp:.1f} deg, lowest point {slow:.1f} mm up")
    lp, llow = pitch_and_low(frame_of("LIE", 1))
    report("lying down: the belly (battery) comes down to the floor", abs(lp) < 1 and llow < 3, f"{llow:.1f} mm")
    # giving the paw: the dog sits on 3 feet, the centre of the body must be inside them
    pose = frame_of("PAW", 2)
    pts = {l: g.foot_point(l, *pose[l]) for l in ("FR", "RL", "RR")}
    tri = [pts["FR"][:2], pts["RL"][:2], pts["RR"][:2]]
    com = np.array([0.0, 0.0])

    def side(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    sgn = [side(tri[i], tri[(i + 1) % 3], com) for i in range(3)]
    inside = all(v > 0 for v in sgn) or all(v < 0 for v in sgn)
    d = abs(side(tri[0], tri[1], com)) / np.linalg.norm(tri[1] - tri[0])
    report("giving the paw: body centre stays inside the 3 standing feet", inside and d > 4, f"margin {d:.1f} mm")


def main():
    say("NAFSAN DOG R1 - fit and collision tests")
    say("1. Printed parts")
    parts_check()
    say("2. Fits")
    servo_fit_checks()
    horn_checks()
    cover_checks()
    motor_checks()
    tail_checks()
    head_checks()
    say("3. Assembled robot")
    static_check()
    say("4. Motion (whole firmware range)")
    motion_check()
    lego_check()
    say("5. Standing, walking and the sketch")
    stand_check()
    say(f"\n{sum(RESULTS)}/{len(RESULTS)} checks passed")
    say("ALL CHECKS PASSED" if all(RESULTS) else "SOME CHECKS FAILED")
    with open(os.path.join(g.HERE, "check_fit_report.txt"), "w", encoding="utf-8") as fh:
        fh.write(OUT.getvalue())
    return all(RESULTS)


if __name__ == "__main__":
    sys.exit(0 if main() else 1)
