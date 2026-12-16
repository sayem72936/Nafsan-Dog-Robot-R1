#!/usr/bin/env python3
"""NAFSAN DOG R1 - step-by-step assembly pictures with labels (callouts) for the build guide.

Run: python assembly_guide.py   ->  ../Images/guide/*.png   (takes a few minutes)
     ONLY=guide_03 python assembly_guide.py   renders just the pictures whose name contains guide_03
"""
import os
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import dog_generator as g         # noqa: E402

OUT = os.path.join(g.IMG_DIR, "guide")
BG = (244, 246, 250)
INK = (38, 50, 56)
ACCENT = (230, 81, 0)
FONT_B = r"C:\Windows\Fonts\segoeuib.ttf"
FONT_R = r"C:\Windows\Fonts\segoeui.ttf"
SS = 2                      # supersampling


def font(path, size):
    try:
        return ImageFont.truetype(path, size)
    except OSError:
        return ImageFont.load_default()


F_TITLE, F_LAB, F_SUB = font(FONT_B, 30), font(FONT_B, 19), font(FONT_R, 16)


def shot(items, name, title, labels, az=-35, el=28, W=1100, H=820, margin=300):
    """Render items, then add a title and labels in the side margins with leader lines.
    labels: list of (text, xyz) or (text, xyz, 'L'/'R'). Text: 'Bold line|smaller line|...'."""
    only = os.environ.get("ONLY")
    if only and not any(k in name for k in only.split(",")):
        return
    tmp = os.path.join(OUT, "_tmp.png")
    g.render(items, tmp, az=az, el=el, W=W * SS, Hh=H * SS, bg=BG)
    img = Image.open(tmp).convert("RGB").resize((W, H), Image.LANCZOS)
    os.remove(tmp)
    top = 70
    canvas = Image.new("RGB", (W + 2 * margin, H + top + 20), BG)
    canvas.paste(img, (margin, top))
    d = ImageDraw.Draw(canvas)
    d.rectangle([0, 0, canvas.width, 8], fill=ACCENT)
    d.text((28, 22), title, font=F_TITLE, fill=INK)

    anchors = []
    for lab in labels:
        text, p = lab[0], lab[1]
        ax, ay = g.project([p])[0] / SS
        ax, ay = ax + margin, ay + top
        side = lab[2] if len(lab) > 2 else ("L" if ax < margin + W / 2 else "R")
        lines = text.split("|")
        hgt = 24 + 20 * (len(lines) - 1)
        anchors.append(dict(ax=ax, ay=ay, side=side, lines=lines, h=hgt))
    for side in "LR":
        grp = sorted([a for a in anchors if a["side"] == side], key=lambda a: a["ay"])
        y = top + 10
        for a in grp:                                   # push down so labels don't overlap
            a["ly"] = max(a["ay"] - a["h"] / 2, y)
            y = a["ly"] + a["h"] + 12
        ymax = canvas.height - 10
        for a in reversed(grp):                         # pull back up if we ran off the bottom
            if a["ly"] + a["h"] > ymax:
                a["ly"] = ymax - a["h"]
            ymax = a["ly"] - 12
    for a in anchors:
        left = a["side"] == "L"
        tx = margin - 22 if left else margin + W + 22
        ly_mid = a["ly"] + 12
        ex = margin - 12 if left else margin + W + 12
        d.line([(a["ax"], a["ay"]), (ex, ly_mid)], fill=ACCENT, width=2)
        d.line([(ex, ly_mid), (tx + (6 if left else -6), ly_mid)], fill=ACCENT, width=2)
        d.ellipse([a["ax"] - 5, a["ay"] - 5, a["ax"] + 5, a["ay"] + 5], fill=ACCENT, outline=(255, 255, 255), width=2)
        y = a["ly"]
        for i, ln in enumerate(a["lines"]):
            f = F_LAB if i == 0 else F_SUB
            w = d.textlength(ln, font=f)
            d.text((tx - w if left else tx, y), ln, font=f, fill=INK if i == 0 else (84, 110, 122))
            y += 24 if i == 0 else 20
    path = os.path.join(OUT, name)
    canvas.save(path, optimize=True)
    print("  picture", name)


# ------------------------------------------------------------------ building blocks
HW = dict(g.hw_static())
TT = ("tt_gearbox", "tt_can", "tt_shaft")
HORN_W = (240, 240, 240)
PIN = {"FL": ("D2", "D3"), "FR": ("D4", "D5"), "RL": ("D6", "D7"), "RR": ("D8", "D9")}
NAME = {"FL": "front-left", "FR": "front-right", "RL": "rear-left", "RR": "rear-right"}
CAL = (0.0, 90.0)                       # calibration pose: thigh straight down, shin horizontal forward
Z_BRD = g.FLOOR_T + g.PAD_H             # underside of the expansion board
LEG_COL = {"thigh": g.DARK, "shin": g.ORANGE, "kneeservo": g.BLUE}


def mv(m, d):
    return m.translate(tuple(float(v) for v in d))


def shift(items, d):
    return [(mv(m, d), c) for m, c in items]


def add(p, d):
    return tuple(np.asarray(p, float) + np.asarray(d, float))


def hw(*names):
    return [(HW[n], g.HW_COL.get(n.split("_")[0] if n.startswith("hipservo") else n, g.BLUE)) for n in names]


def col_of(n):
    return g.HW_COL.get(n, g.SILVER if n in ("tt_screws", "tt_nuts", "pivot_screw", "cover_screws") else g.BLUE)


def hwc(*names):
    return [(HW[n], col_of(n)) for n in names]


def hip_servos(legs=g.LEGS):
    return [(HW[f"hipservo_{leg}"], g.BLUE) for leg in legs]


def out(leg):
    return np.array([0.0, g.HIPS[leg][1], 0.0])


def leg_items(leg, parts=("hiphorn", "thigh", "kneeservo", "kneehorn", "shin"), offset=None, pose=None):
    a1, k = pose or g.STAND
    offset = offset or {}
    la = g.leg_assembly(leg, a1, k)
    return [(mv(la[n], offset.get(n, (0, 0, 0))), LEG_COL.get(n, HORN_W)) for n in parts]


def knee_pt(leg, pose=None, dw=0.0):
    a1, _ = pose or g.STAND
    return tuple(g.pt(g.T_thigh(leg, a1), (g.L1, 0, g.THIGH_OUT + dw)))


def hip_pt(leg, dw=0.0):
    return tuple(g.pt(g.T_thigh(leg, 0), (0, 0, dw)))


def chassis():
    return [(g.chassis(), g.DARK)]


def roof(tail=True, with_head=False):
    it = [(g.cover(), g.ORANGE)] + hwc("switch", "hc05", "neckservo", "cover_screws", "pivot_screw",
                                       "tt_screws", "tt_nuts", *TT)
    if tail:
        it += [(m, g.PART_COL[n]) for n, m in g.tail_assembly(0).items()]
    if with_head:
        it += [(m, g.PART_COL.get(n, HORN_W)) for n, m in g.head_assembly(0).items()]
    return it


def inside_parts():
    return chassis() + hip_servos() + hwc("battery", "buck", "board", "buzzer", "drv", "drv_plugs")


def main():
    os.makedirs(OUT, exist_ok=True)
    print("Building parts ...")
    g.chassis(), g.cover(), g.head(), g.thigh(), g.shin(), g.tail(), g.crank()
    x0b = g.BOARD_CX - g.BOARD[0] / 2

    # ------------------------------------------------------------------ 0. parts map (exploded)
    R, HD = 70.0, 50.0                          # roof lift, head lift above the roof
    it = chassis() + hip_servos() + shift(hwc("battery", "buck"), (0, 0, -35)) + shift(hwc("board"), (0, 0, 10))
    for leg in g.LEGS:
        o = out(leg)
        it += leg_items(leg, ("hiphorn", "thigh", "kneeservo"), offset={n: o * 22 for n in ("hiphorn", "thigh", "kneeservo")})
        it += leg_items(leg, ("kneehorn", "shin"), offset={n: o * 44 for n in ("kneehorn", "shin")})
    it += shift(roof(), (0, 0, R))
    it += shift([(m, g.PART_COL.get(n, HORN_W)) for n, m in g.head_assembly(0).items()], (0, 0, R + HD))
    shot(it, "guide_00_parts_map.png", "Which part goes where", [
        ("Head|printed - HC-SR04 eyes inside", add(g.pt(g.T_head(0), (0, -20, g.HEAD_TOP)), (0, 0, R + HD))),
        ("Roof cover|printed, orange", (10, 24, g.TOP + R)),
        ("Neck servo|in the roof, turns the head", (g.X_NECK, 6, g.TOP + R + 8)),
        ("Tail + crank|driven by the TT motor", add(g.pt(g.T_lever(0), (-26, 0, g.LEVER_Z1 + 22)), (0, 0, R))),
        ("TT gear motor|hangs under the roof", (-20, -10, g.WALL_H - 18 + R)),
        ("Nano + expansion board|on the 4 floor pads", (x0b + 50, -20, Z_BRD + 10 + 24)),
        ("Chassis|printed, dark", (-30, -g.BODY_Y, 30)),
        ("Hip servo x4|in the side walls", (-g.HIP_X, -g.BODY_Y - 8, g.HIP_Z)),
        ("Thigh x4 + knee servo x4", add(knee_pt("RR"), out("RR") * 22)),
        ("Shin x4|printed, orange", add(g.foot_point("FR"), out("FR") * 44 + (0, 0, 6))),
        ("2 x 18650 holder|strapped under the floor", (g.BATT_X, -20, -35 - 18)),
        ("5 V buck converter|under the floor, front", (45, -8, -35 - 4)),
    ], az=-60, el=22, W=1150, H=980)

    # ------------------------------------------------------------------ 1. hip servos
    pull = 40.0
    it = chassis() + hip_servos(("FL", "RL", "RR")) + shift(hip_servos(("FR",)), out("FR") * pull)
    T = g.T_hip_servo("FR")
    shaft = add(g.pt(T, (0, 0, g.SV_H + 4)), out("FR") * pull)
    ear = add(g.pt(T, (g.FL_HOLES[0], 0, g.FL_Z + g.FL_T)), out("FR") * pull)
    shot(it, "guide_01_hip_servos.png", "Step 1 - Hip servos into the side walls", [
        ("Shaft OUTWARD, near the TOP|case slides in from outside", shaft),
        ("Ears on the outer wall|2 ear screws into the pilot holes", ear),
        ("Window|cable stays inside, runs to the board", (g.HIP_X - 3, -g.BODY_Y, g.HIP_Z - 14)),
        ("Knee-cable notch|the knee servo cable comes in here", (-36, g.BODY_Y, g.WALL_H)),
        ("Same for all 4 corners", (-g.HIP_X, g.BODY_Y + 8, g.HIP_Z)),
    ], az=-55, el=24)

    # ------------------------------------------------------------------ 2. battery + buck (from below)
    it = chassis() + hip_servos() + hwc("battery", "buck")
    shot(it, "guide_02_battery_buck.png", "Step 2 - Battery and buck converter (underneath)", [
        ("2 x 18650 holder|cells facing down", (g.BATT_X + 10, 10, -g.BATT[2])),
        ("2 velcro straps|through the 4 slots", (g.BATT_X - g.STRAP_X, -22.75, 0.0)),
        ("Buck converter|foam tape, in front|set it to 5.0 V first!", (45, 0, -6)),
        ("Power wires|up through this hole", (42, 12.7, 0.0)),
    ], az=-140, el=-40)

    # ------------------------------------------------------------------ 3. board
    lift = 28.0
    it = chassis() + hip_servos() + hwc("battery", "buck", "buzzer") + shift(hwc("board"), (0, 0, lift)) \
        + shift(hwc("drv", "drv_plugs"), (0, 0, 62))
    shot(it, "guide_03_board.png", "Step 3 - Nano expansion board, buzzer and motor driver", [
        ("Expansion board + Nano|foam tape on the 4 pads", (g.BOARD_CX + 10, -15, Z_BRD + lift + 2)),
        ("USB + DC jack to the REAR|USB reaches the hole in the back wall", (x0b, 0, Z_BRD + lift + 6)),
        ("S-V-G servo headers|D2..D10 for the 9 servos", (x0b + 20, g.BOARD[1] / 2 - 4, Z_BRD + lift + 24)),
        ("USB hole", (-g.BODY_X, 0, 20)),
        ("Buzzer (optional)|double-sided tape", (g.BUZZER[0], g.BUZZER[1], g.FLOOR_T + 9)),
        ("DRV8833 tail motor driver|foam tape on the floor, rear left|pins UP", (g.DRV[0], g.DRV[1] + 4, g.FLOOR_T + 62 + 4)),
        ("4 raised pads|the straps pass under the board", (26, -12, g.FLOOR_T + g.PAD_H)),
    ], az=-35, el=34)

    # ------------------------------------------------------------------ 4. roof parts (seen from below)
    dn, up = 28.0, 26.0
    it = [(g.cover(), g.ORANGE)] + hwc("switch", "hc05") + shift(hwc(*TT, "tt_nuts"), (0, 0, -dn)) \
        + shift(hwc("tt_nuts"), (0, 0, -dn - 14)) + shift(hwc("tt_screws"), (0, 0, up)) + shift(hwc("neckservo"), (0, 0, up))
    xsc = g.X_SHAFT + g.TT_HOLE_DX
    shot(it, "guide_04_roof.png", "Step 4 - Under the roof: TT motor, neck servo, switch, HC-05", [
        ("TT gear motor|shaft UP through the big hole", (-20, 0, g.WALL_H - g.TT_T - dn)),
        ("2 x M3 x 25|from the top, in the counterbores", (xsc, g.TT_HOLE_DY, g.TOP + up + 2)),
        ("2 x M3 nuts|under the gearbox", (xsc, -g.TT_HOLE_DY, g.WALL_H - g.TT_T - dn - 14)),
        ("Neck servo|drops in from the top, ears on the roof", (g.X_NECK, 0, g.TOP + up + 12)),
        ("Rocker switch|clips in from the top", (g.SWITCH[0], g.SWITCH[1], g.TOP - 17)),
        ("HC-05|double-sided tape under the roof", (3, -20, g.WALL_H - 4.5)),
    ], az=-125, el=-28)

    # ------------------------------------------------------------------ 5. crank + tail
    it = [(g.cover(), g.ORANGE)] + hwc("switch", "neckservo", *TT, "tt_screws")
    tl = g.tail_assembly(0)
    it += [(mv(tl["crank"], (0, 0, 14)), g.DARK), (mv(tl["tail"], (0, 0, 30)), g.ORANGE),
           (mv(HW["pivot_screw"], (0, 0, 46)), g.SILVER)]
    shot(it, "guide_05_tail.png", "Step 5 - Crank and tail", [
        ("Crank|press onto the motor shaft (D-hole)", (g.X_SHAFT + 7, 0, g.CRANK_Z0 + 3 + 14)),
        ("Tail lever|the crank pin runs in its slot", tuple(g.pt(g.T_lever(0), (14, 0, g.LEVER_Z1 + 30)))),
        ("M3 x 10 pivot screw|snug, NOT tight: the tail must swing", (g.X_PIVOT, 0, g.LEVER_Z1 + 48)),
        ("Pivot boss|the screw cuts its own thread", (g.X_PIVOT, 0, 54.8)),
        ("Turn the shaft by hand|the tail wags +-19 deg", tuple(g.pt(g.T_lever(0), (-28, 0, g.LEVER_Z1 + 56)))),
    ], az=-125, el=32)

    # ------------------------------------------------------------------ 6. knee servos into the thighs
    up = 26.0
    ks = g.apply(g.servo_body(), g.T_KNEE_SERVO)
    it = [(g.thigh(), g.DARK), (mv(ks, (0, 0, up)), g.BLUE)]
    shaft = g.pt(g.T_KNEE_SERVO, (0, 0, g.SV_H + 3))
    ear_k = g.pt(g.T_KNEE_SERVO, (g.FL_HOLES[1], 0, g.FL_Z + g.FL_T))
    shot(it, "guide_06_knee_servos.png", "Step 6 - Knee servos into the thighs (x4)", [
        ("Knee servo|push in from the OUTER face", add(g.pt(g.T_KNEE_SERVO, (g.CASE_X0 + 4, 0, g.SV_H / 2)), (0, 0, up))),
        ("Shaft at the knee end|pointing out (up here)", add(shaft, (0, 0, up))),
        ("Ears on the outer face|2 ear screws into the pilot holes", (ear_k[0], 0, g.THIGH_OUT)),
        ("Thigh (printed)|ribs face the body", (g.L1 - 10, 9, g.THIGH_OUT)),
        ("Hip-horn pocket|on the inner face", (0, 0, g.THIGH_OUT)),
    ], az=55, el=34, W=1000, H=760)

    # ------------------------------------------------------------------ 7. wiring + upload + centre
    it = inside_parts() + shift(hwc("neckservo"), (0, 0, 10))
    labels = []
    for leg in g.LEGS:
        o = out(leg) * 30
        it += leg_items(leg, ("thigh", "kneeservo"), offset={"thigh": o, "kneeservo": o}, pose=CAL)
        labels.append((f"{NAME[leg].capitalize()}|hip {PIN[leg][0]}, knee {PIN[leg][1]}", add(knee_pt(leg, CAL), o)))
    shot(it, "guide_07_wiring.png", "Step 7 - Wire, upload, centre all 9 servos", labels + [
        ("Neck servo D10|already fitted in the roof", (g.X_NECK, 0, g.TOP + 10 + 8)),
        ("Plug order S-V-G|orange on S, brown on G", (x0b + 30, g.BOARD[1] / 2 - 4, Z_BRD + 24)),
        ("Upload, switch on, send C|all 9 servos go to 90 deg", (g.BOARD_CX, 0, Z_BRD + 12)),
    ], az=-90, el=62)

    # ------------------------------------------------------------------ 8. fit the thighs
    up = 28.0
    box = [(g.box(-40, 40, -24, 24, g.Z_GROUND - 40, -g.BATT[2]), (205, 180, 140))]
    it = inside_parts() + roof() + box
    for leg in g.LEGS:
        o = out(leg) * up if leg == "FR" else (0, 0, 0)
        it += leg_items(leg, ("hiphorn", "thigh", "kneeservo"), offset={n: o for n in ("hiphorn", "thigh", "kneeservo")}, pose=CAL)
    shot(it, "guide_08_thighs.png", "Step 8 - Fit the thighs (power ON, servos at 90 deg)", [
        ("Horn into the thigh's pocket|then push onto the hip shaft", add(hip_pt("FR"), out("FR") * up)),
        ("Thigh points STRAIGHT DOWN", add(knee_pt("FR", CAL), out("FR") * up)),
        ("Horn screw|through the hole on the outside", add(hip_pt("FR", g.THIGH_OUT), out("FR") * (up + 2))),
        ("Dog on a box|so the legs hang free", (-25, -24, -62)),
        ("Off by a bit?|move the horn 1 spline tooth", knee_pt("RR", CAL)),
    ], az=-60, el=18)

    # ------------------------------------------------------------------ 9. fit the shins
    it = inside_parts() + roof() + box
    for leg in g.LEGS:
        o = out(leg) * 26 if leg == "FR" else (0, 0, 0)
        it += leg_items(leg, offset={"kneehorn": o, "shin": o}, pose=CAL)
    foot = g.foot_point("FR", *CAL)
    shot(it, "guide_09_shins.png", "Step 9 - Fit the shins (power still ON)", [
        ("Horn into the shin's pocket|then push onto the knee shaft", add(knee_pt("FR", CAL), out("FR") * 28)),
        ("Shin points FORWARD|level with the floor", add(foot, out("FR") * 26 + (0, 0, 6))),
        ("Horn screw|from the outside", add(knee_pt("FR", CAL, 3), out("FR") * 26)),
        ("All 4 the same|knees bend backwards when standing", g.foot_point("RR", *CAL)),
    ], az=-60, el=14)

    # ------------------------------------------------------------------ 10. head
    up, back = 30.0, 34.0
    ha = g.head_assembly(0)
    it = inside_parts() + roof() + [(ha["neckhorn"], HORN_W), (mv(ha["head"], (0, 0, up)), g.ORANGE),
                                    (mv(ha["sr04"], (-back, 0, up + 10)), g.PART_COL["sr04"])]
    for leg in g.LEGS:
        it += leg_items(leg, pose=CAL)
    hp = lambda u, v, w, d=(0, 0, 0): add(g.pt(g.T_head(0), (u, v, w)), d)       # noqa: E731
    shot(it, "guide_10_head.png", "Step 10 - Eyes into the head, head onto the neck", [
        ("HC-SR04|slides in from the back, pins DOWN", hp(g.SR04_X - 6, -10, g.SR04_Z0 + 12, (-back, 0, up + 10))),
        ("Zip tie through the 2 slots|holds the board in", hp(g.SR04_X - 5, -24, g.EYE_Z, (0, 0, up))),
        ("Head faces FORWARD|horn in the chin pocket", hp(10, -15, 0, (0, 0, up))),
        ("Horn screw|screwdriver through the top hole", hp(0, 0, g.HEAD_TOP, (0, 0, up))),
        ("4 jumper wires to D11 / D12|loose loop so the head can turn", (g.X_NECK - 14, 10, g.TOP + 2)),
    ], az=-125, el=24)

    # ------------------------------------------------------------------ 11. roof on
    lift = 50.0
    it = inside_parts()
    for leg in g.LEGS:
        it += leg_items(leg)
    it += shift(roof(with_head=True), (0, 0, lift))
    sx, sy = g.POSTS[1]
    shot(it, "guide_11_roof.png", "Step 11 - Roof on", [
        ("Head at the FRONT", (g.X_NECK + 20, -20, g.TOP + lift + 30)),
        ("Wire the switch + HC-05 first|(section 5)", (g.SWITCH[0], g.SWITCH[1], g.TOP + lift + 2)),
        ("Knee servo cables|through the notches in the wall top", (36, -g.BODY_Y, g.WALL_H)),
        ("4 x M3 x 10|into the corner posts", (sx, sy, g.TOP + lift + 2)),
        ("Tail at the back", tuple(add(g.pt(g.T_lever(0), (-26, 0, g.LEVER_Z1 + 20)), (0, 0, lift)))),
    ], az=-60, el=24)

    # ------------------------------------------------------------------ 12. finished
    it = g.ground(g.assembly_items())
    shot(it, "guide_12_finished.png", "Finished - now trim the servos (section 8)", [
        ("HC-SR04 eyes|auto-avoid and follow-me", tuple(g.pt(g.T_head(0), (g.HEAD_XF + 3, -g.SR04_EYE_DY, g.EYE_Z)))),
        ("Power switch", (g.SWITCH[0], g.SWITCH[1], g.TOP + 4)),
        ("Hip servo|swings the thigh forward / back", hip_pt("FR", g.THIGH_OUT)),
        ("Knee servo|bends the shin", knee_pt("FR")),
        ("Foot", g.foot_point("FR")),
        ("Wagging tail", tuple(g.pt(g.T_lever(0), (-28, 0, g.LEVER_Z1 + 24)))),
    ], az=-30, el=16)


if __name__ == "__main__":
    main()
