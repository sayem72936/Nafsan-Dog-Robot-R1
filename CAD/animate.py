#!/usr/bin/env python3
"""NAFSAN DOG R1 - 3D animation video (assembly, walking, tricks, auto avoid, follow me).

The legs, head and tail are driven by a line-by-line Python copy of the Arduino sketch (same gaits,
same trick key frames, same inverse kinematics and joint limits, same 50 Hz tick), so the video
shows what the real dog does. The body is placed on the floor by keeping the feet that touch the
ground where they are (no foot sliding), and tilts when the dog sits, bows or gives its paw.

Run:  python animate.py              -> ../Images/dog_animation.mp4 + dog_animation_preview.gif
      python animate.py --test       -> a few still frames in ../Images/anim_test/
Needs manifold3d, numpy, pillow and ffmpeg on the PATH.
"""
import math
import multiprocessing as mp
import os
import re
import shutil
import subprocess
import sys

import numpy as np
from manifold3d import Manifold
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import dog_generator as g          # noqa: E402
import kit_models as km            # noqa: E402
import photo_render as pr          # noqa: E402

FPS = 30
W, H = 1280, 720
RS = 1.5                               # render at 1.5 x size, then scale down (anti-aliasing)
OUT_MP4 = os.path.join(g.IMG_DIR, "dog_animation.mp4")
OUT_GIF = os.path.join(g.IMG_DIR, "dog_animation_preview.gif")
FRAMES = os.path.join(g.HERE, "_frames")
SKETCH = os.path.join(g.ROOT, "Arduino", "NafsanDogR1", "NafsanDogR1.ino")
BG_TOP, BG_BOT = np.array([226, 233, 242.0]), np.array([246, 248, 251.0])
TILE = 100.0
TILE_A, TILE_B = (212, 218, 226), (236, 238, 242)
ACCENT = (230, 81, 0)
INK = (38, 50, 56)
SKIN = (236, 188, 156)
FONT_B = r"C:\Windows\Fonts\segoeuib.ttf"
FONT_R = r"C:\Windows\Fonts\segoeui.ttf"
TAIL_REV_S = 2.5                       # TT motor (1:48) at 5 V with the crank: about 2.5 turns per second


# ============================================================================ firmware copy
def sketch_consts():
    txt = open(SKETCH, encoding="utf-8").read()

    def f(name):
        return float(re.search(rf"\b{name}\s*=\s*(-?[\d.]+)", txt).group(1))
    frames = {}
    for name in ("SIT", "LIE", "PAW", "BOW", "DANCE", "HAPPY", "LOOK", "PUSHUPS"):
        body = re.search(name + r"\[\] PROGMEM = \{(.*?)\n\};", txt, re.S).group(1)
        rows = re.findall(r"\{\{([^}]*)\},\s*\{([^}]*)\},\s*(-?\d+),\s*(\d+),\s*(\d+)\}", body)
        frames[name] = [([float(v) for v in xs.split(",")], [float(v) for v in hs.split(",")], float(p), int(fl), int(t))
                        for xs, hs, p, fl, t in rows]
    return f, frames


F, FR = sketch_consts()
L1, L2, STAND_H = F("L1"), F("L2"), F("STAND_H")
HIP_MIN, HIP_MAX, REAR_HIP_MAX = F("HIP_MIN"), F("HIP_MAX"), F("REAR_HIP_MAX")
KNEE_MIN, KNEE_MAX = F("KNEE_MIN"), F("KNEE_MAX")
SHIN_MIN, SHIN_MAX, REAR_SHIN_MAX = F("SHIN_MIN"), F("SHIN_MAX"), F("REAR_SHIN_MAX")
PAN_MIN, PAN_MAX = F("PAN_MIN"), F("PAN_MAX")
STRIDE, TURN, STRIDE_MAX, REAR_X, LIFT = F("STRIDE"), F("TURN"), F("STRIDE_MAX"), F("REAR_X"), F("LIFT")
HEIGHT_MIN, HEIGHT_MAX, MAX_STEP, TICK = F("HEIGHT_MIN"), F("HEIGHT_MAX"), F("MAX_STEP"), F("TICK_MS")
AVOID_CM = F("AVOID_CM")
assert abs(STAND_H - (g.STAND_H - g.FOOT_R)) < 1e-6 and L1 == g.L1 and L2 == g.L2


def smooth(s):
    return 0.5 - 0.5 * math.cos(math.pi * s)


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def leg_ik(l, x, h):
    """legIK() of the sketch: foot (x, h) -> (hip, knee) in degrees, inside the tested range."""
    d = clamp(math.hypot(x, h), abs(L1 - L2) + 1.0, L1 + L2 - 0.5)
    phi = math.atan2(x, h)
    beta = math.acos(clamp((L1 * L1 + d * d - L2 * L2) / (2 * L1 * d), -1, 1))
    gam = math.acos(clamp((L1 * L1 + L2 * L2 - d * d) / (2 * L1 * L2), -1, 1))
    hip = math.degrees(phi - beta)
    knee = 180.0 - math.degrees(gam)
    rear = l >= 2
    hip = clamp(hip, HIP_MIN, REAR_HIP_MAX if rear else HIP_MAX)
    knee = clamp(knee, KNEE_MIN, KNEE_MAX)
    smax = REAR_SHIN_MAX if rear else SHIN_MAX
    if hip + knee > smax:
        knee = smax - hip
    if hip + knee < SHIN_MIN:
        knee = SHIN_MIN - hip
    return hip, clamp(knee, KNEE_MIN, KNEE_MAX)


class Firmware:
    """The sketch's loop(), handle(), gaitPose(), autoAvoid() and followMe(), tick by tick."""

    def __init__(self):
        self.height, self.speed, self.trot = 0.0, 6, True
        self.fx, self.fh = [0.0] * 4, [STAND_H] * 4
        self.tx, self.th = [0.0] * 4, [STAND_H] * 4
        self.pan = self.pan_tgt = 0.0
        self.vx = self.wz = 0.0
        self.phase, self.walking = 0.0, False
        self.tail_on, self.tail_until = False, 1500.0
        self.action = None
        self.mode, self.astate, self.until = "MANUAL", 0, 0.0
        self.dist, self.dl, self.dr = 400, 0, 0
        self.now = 0.0
        self.barks = [0.0]                 # times the dog barks (shown on screen)
        self.wag = False

    def stand_targets(self):
        for l in range(4):
            self.tx[l], self.th[l] = 0.0, STAND_H + self.height

    def bark(self):
        self.barks.append(self.now)

    def start_action(self, name, hold=False):
        self.walking, self.vx, self.wz = False, 0.0, 0.0
        self.action = dict(f=FR[name], i=0, hold=hold, t0=self.now, fx=list(self.fx), fh=list(self.fh), pan=self.pan)
        if FR[name][0][3] & 2:
            self.bark()

    def stop_all(self):
        self.action, self.walking, self.vx, self.wz = None, False, 0.0, 0.0
        self.stand_targets()
        self.pan_tgt = 0.0

    def drive(self, x, w):
        self.action = None
        if not self.walking:
            self.walking, self.phase = True, 0.0
        self.vx, self.wz = x, w

    def halt(self):
        self.walking, self.vx, self.wz = False, 0.0, 0.0
        self.stand_targets()

    def handle(self, c):
        if c.isdigit():
            self.speed = int(c) + 1
            return
        d = {"F": (1, 0), "B": (-1, 0), "L": (0, 1), "R": (0, -1), "G": (1, .7), "I": (1, -.7), "H": (-1, -.7),
             "J": (-1, .7)}
        tricks = {"O": ("SIT", True), "Z": ("LIE", True), "X": ("PAW", False), "Y": ("BOW", False),
                  "E": ("DANCE", False), "Q": ("HAPPY", False), "z": ("PUSHUPS", False)}
        if c in d:
            self.drive(*d[c])
        elif c == "S":
            if self.mode == "MANUAL" and self.walking:
                self.halt()
        elif c == "U":
            self.height = min(self.height + 4, HEIGHT_MAX)
            if not self.walking and not self.action:
                self.stand_targets()
        elif c == "u":
            self.height = max(self.height - 4, HEIGHT_MIN)
            if not self.walking and not self.action:
                self.stand_targets()
        elif c in "Kk":
            self.trot = c == "K"
        elif c == "P":
            self.mode = "MANUAL"
            self.stop_all()
        elif c in tricks:
            self.mode = "MANUAL"
            self.start_action(*tricks[c])
        elif c == "T":
            if not self.walking:
                self.start_action("LOOK")
        elif c == "<":
            self.pan_tgt = clamp(self.pan_tgt + 20, PAN_MIN, PAN_MAX)
        elif c == ">":
            self.pan_tgt = clamp(self.pan_tgt - 20, PAN_MIN, PAN_MAX)
        elif c == "^":
            self.pan_tgt = 0.0
        elif c in "Ww":
            self.tail_on = c == "W"
        elif c == "V":
            self.bark()
        elif c == "A":
            self.mode, self.astate, self.action = "AVOID", 0, None
        elif c == "N":
            self.mode, self.astate, self.action = "FOLLOW", 0, None
        elif c in "MD":
            self.mode = "MANUAL"
            self.stop_all()
            if c == "D":
                self.tail_on = False

    def gait(self, dt):
        period = 1300 - 70 * self.speed
        if not self.trot:
            period *= 1.6
        self.phase += dt / period
        if self.phase >= 1:
            self.phase -= 1
        offT, offW = (0.0, 0.5, 0.5, 0.0), (0.25, 0.75, 0.0, 0.5)
        duty = 0.5 if self.trot else 0.75
        h = STAND_H + self.height
        for l in range(4):
            left = l in (0, 2)
            a = self.vx * STRIDE + (-self.wz if left else self.wz) * TURN
            a = clamp(a, -STRIDE_MAX, STRIDE_MAX)
            c = REAR_X if l >= 2 else 0.0
            p = self.phase - (offT[l] if self.trot else offW[l])
            if p < 0:
                p += 1
            if p < 1 - duty:
                s = p / (1 - duty)
                self.fx[l] = c - a + 2 * a * smooth(s)
                self.fh[l] = h - LIFT * math.sin(math.pi * s)
            else:
                s = (p - (1 - duty)) / duty
                self.fx[l] = c + a - 2 * a * s
                self.fh[l] = h

    def auto_avoid(self):
        n, st = self.now, self.astate
        if st == 0:
            self.pan_tgt = 0.0
            if self.dist < AVOID_CM:
                self.halt()
                self.bark()
                self.astate, self.until = 1, n + 700
            else:
                self.drive(1, 0)
        elif st == 1:
            self.pan_tgt = 60.0
            if n > self.until:
                self.dl, self.astate, self.until = self.dist, 2, n + 1100
        elif st == 2:
            self.pan_tgt = -60.0
            if n > self.until:
                self.dr, self.astate, self.pan_tgt = self.dist, 3, 0.0
        elif st == 3:
            if max(self.dl, self.dr) < AVOID_CM:
                self.drive(-1, 0)
                self.astate, self.until = 4, n + 1500
            else:
                self.drive(0, 1 if self.dl > self.dr else -1)
                self.astate, self.until = 5, n + 1800
        elif st == 4:
            if n > self.until:
                self.drive(0, 1)               # the sketch picks left or right at random: left here
                self.astate, self.until = 5, n + 2200
        elif st == 5:
            if n > self.until:
                self.astate = 0

    def follow_me(self):
        if self.dist < 12:
            self.drive(-1, 0)
            self.tail_until = 0
        elif self.dist < 20:
            if self.walking:
                self.halt()
            self.tail_until = self.now + 300
        elif self.dist < 50:
            self.drive(1, 0)
        elif self.walking:
            self.halt()
        self.pan_tgt = 0.0

    def tick(self, dist_cm=400):
        self.now += TICK
        if int(self.now) % 100 == 0:
            self.dist = dist_cm
        if not self.action:
            if self.mode == "AVOID":
                self.auto_avoid()
            elif self.mode == "FOLLOW":
                self.follow_me()
        wag = self.tail_on or self.now < self.tail_until
        a = self.action
        if a:
            xs, hs, pan, flags, t = a["f"][a["i"]]
            s = min((self.now - a["t0"]) / (t * 10.0), 1.0)
            e = smooth(s)
            for l in range(4):
                self.fx[l] = a["fx"][l] + (xs[l] - a["fx"][l]) * e
                self.fh[l] = a["fh"][l] + (hs[l] - a["fh"][l]) * e
            self.pan = a["pan"] + (pan - a["pan"]) * e
            if flags & 1:
                wag = True
            if s >= 1:
                a["fx"], a["fh"], a["pan"] = list(self.fx), list(self.fh), self.pan
                if a["i"] + 1 >= len(a["f"]):
                    if a["hold"]:
                        self.tx, self.th, self.pan_tgt = list(self.fx), list(self.fh), self.pan
                    else:
                        self.stand_targets()
                        self.pan_tgt = 0.0
                    self.action = None
                else:
                    a["i"] += 1
                    a["t0"] = self.now
                    if a["f"][a["i"]][3] & 2:
                        self.bark()
        elif self.walking:
            self.gait(TICK)
        else:
            for l in range(4):
                self.fx[l] += clamp(self.tx[l] - self.fx[l], -MAX_STEP, MAX_STEP)
                self.fh[l] += clamp(self.th[l] - self.fh[l], -MAX_STEP, MAX_STEP)
        if not self.action:
            self.pan += clamp(self.pan_tgt - self.pan, -4.0, 4.0)
        self.wag = wag
        joints = [leg_ik(l, self.fx[l], self.fh[l]) for l in range(4)]
        return joints, clamp(self.pan, PAN_MIN, PAN_MAX)


# ============================================================================ script
# (time s, command)   - what the phone app sends
COMMANDS = [(5.0, "Q"), (6.8, "W"), (6.8, "F"), (12.2, "L"), (15.4, "k"), (15.4, "F"), (20.2, "S"), (20.3, "K"),
            (20.4, "w"), (20.6, "O"), (22.4, "X"), (26.2, "Y"), (29.0, "E"), (32.8, "z"), (35.6, "T"),
            (39.2, "Z"), (41.2, "P"), (42.6, "A"), (52.6, "M"), (53.4, "N"), (63.0, "M"), (63.2, "Q")]
T_END = 68.0
T_WALL = 42.6                           # wall appears in front of the dog (auto avoid)
T_HAND = 53.0                           # hand comes down in front of the dog (follow me)
# (start s, key chip, title, sub line)
CAPTIONS = [(5.0, "Q", "Hello!", "happy: bark, wag and bounce"),
            (6.8, "F + W", "Trot forward, tail wagging", "diagonal legs step together"),
            (12.2, "L", "Turn on the spot", ""),
            (15.4, "k", "Walk gait", "one leg at a time - slow and steady"),
            (20.6, "O", "Sit", "rear legs fold, nose up"),
            (22.4, "X", "Give paw", "balances on 3 legs"),
            (26.2, "Y", "Play bow", "chest down, tail wagging"),
            (29.0, "E", "Dance", ""),
            (32.8, "z", "Push-ups", ""),
            (35.6, "T", "Look around", "the neck servo turns the HC-SR04 eyes"),
            (39.2, "Z / P", "Lie down, stand up", ""),
            (42.6, "A", "Auto avoid", "sees the wall, barks, looks left and right, turns away"),
            (53.4, "N", "Follow me", "keeps a hand's distance: follows, wags, backs off"),
            (63.2, None, None, None)]
# camera key frames: (time s, azimuth deg, elevation deg, px per mm)
CAM = [(0.0, -70, 26, 1.6), (3.2, -50, 22, 2.1), (4.8, -40, 18, 2.9), (6.6, -40, 16, 2.9), (7.6, -85, 14, 2.5),
       (12.0, -110, 18, 2.5), (15.2, -60, 20, 2.6), (20.2, -95, 10, 2.6), (22.0, -60, 12, 3.0), (26.0, -30, 12, 3.0),
       (28.8, -75, 10, 3.0), (32.6, -40, 16, 3.0), (35.4, -20, 10, 3.0), (39.0, -60, 18, 3.0), (42.4, -110, 24, 2.0),
       (52.4, -150, 26, 2.0), (53.4, -125, 20, 2.0), (62.8, -115, 20, 2.0), (64.0, -50, 16, 2.9), (68.0, -10, 16, 2.9)]
FLY_DUR = 0.75


def fly_offsets():
    """group -> (offset in the body frame, start time) for the assembly intro."""
    off = {"chassis": (np.zeros(3), 0.0), "hipservos": (np.array([0, 0, 80.0]), 0.6),
           "battery": (np.array([0, 0, -150.0]), 1.0), "buck": (np.array([0, 0, -150.0]), 1.1),
           "board": (np.array([0, 0, 110.0]), 1.4), "roof": (np.array([0, 0, 120.0]), 2.8),
           "head": (np.array([0, 0, 190.0]), 3.3), "tail": (np.array([-120, 0, 60.0]), 3.6)}
    for leg in g.LEGS:
        s = g.HIPS[leg][1]
        off[f"thigh_{leg}"] = (np.array([0, s * 90.0, 20.0]), 1.9)
        off[f"shin_{leg}"] = (np.array([0, s * 140.0, 20.0]), 2.3)
    return off


def ease_io(s):
    s = clamp(s, 0, 1)
    return s * s * (3 - 2 * s)


def offset_at(t, off):
    vec, t0 = off
    return vec * (1 - ease_io((t - t0) / FLY_DUR))


# ============================================================================ geometry
def tri(m):
    v, t = g.mesh_arrays(m)
    return v[t]


def xf(tris, T):
    R, t = T
    return tris @ np.asarray(R).T + t


def rot_y(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_x(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


class Model:
    """The dog as photo_render items (true-colour bought parts from kit_models)."""

    def __init__(self):
        hw = dict(g.hw_static())
        P = pr.prepare
        E = np.eye(3), np.zeros(3)
        mg = km.servo_robot("MG90S")
        self.groups = {
            "chassis": [P(g.chassis(), g.DARK, "print")],
            "hipservos": [it for leg in g.LEGS for it in km.place(mg, g.T_hip_servo(leg))],
            "battery": km.battery_robot(),
            "buck": km.buck_robot(),
            "board": km.shield_robot() + [P(hw["buzzer"], km.BLACK, "plastic")],
            "roof": [P(g.cover(), g.ORANGE, "print"), P(hw["switch"], km.BLACK, "plastic"),
                     P(hw["hc05"], km.PCB_BLUE, "pcb"), P(hw["cover_screws"], km.SILVER, "metal"),
                     P(hw["pivot_screw"], km.SILVER, "metal"), P(hw["tt_screws"], km.SILVER, "metal"),
                     P(hw["tt_nuts"], km.SILVER, "metal", False)] + km.tt_robot() +
                    km.place(km.servo_robot("SG90"), g.T_neck_servo()),
        }
        del E
        self.horn0, self.horn180 = km.horn_items(0.0), km.horn_items(180.0)
        self.kservo = mg
        self.thigh, self.shin = [P(g.thigh(), g.DARK, "print")], [P(g.shin(), g.ORANGE, "print")]
        self.head = [P(g.head(), g.ORANGE, "print")] + km.sr04_head_frame()
        self.crank, self.tail = [P(g.crank(), g.DARK, "print")], [P(g.tail(), g.ORANGE, "print")]

    def robot(self, joints, pan, phi, pose, t=None):
        """World items of the whole dog. pose = (R, t) body -> world."""
        offs = fly_offsets() if t is not None and t < 4.6 else None
        I3 = np.eye(3)

        def d(name):
            return offset_at(t, offs[name]) if offs else np.zeros(3)
        body = []
        for n, parts in self.groups.items():
            o = d(n)
            body += [pr.xf_item(it, (I3, o)) for it in parts]
        Th = g.T_head(pan)
        o = d("head")
        body += km.place(self.head + self.horn180, Th, o)
        o = d("tail")
        body += km.place(self.crank, g.T_crank(phi), o) + km.place(self.tail, g.T_lever(g.tail_angle(phi)), o)
        for l, leg in enumerate(g.LEGS):
            a1, k = joints[l]
            Tt, Ts = g.T_thigh(leg, a1), g.T_shin(leg, a1, k)
            o = d(f"thigh_{leg}")
            body += km.place(self.horn0 + self.thigh, Tt, o) + km.place(self.kservo, g.compose(Tt, g.T_KNEE_SERVO), o)
            o = d(f"shin_{leg}")
            body += km.place(self.horn0 + self.shin, Ts, o)
        return [pr.xf_item(it, pose) for it in body]


def feet(joints):
    return np.array([g.foot_point(leg, *joints[l]) for l, leg in enumerate(g.LEGS)])


BELLY = np.array([[g.BATT_X + sx * g.BATT[0] / 2, sy * g.BATT[1] / 2, -g.BATT[2]] for sx in (1, -1) for sy in (1, -1)])


def tilt_for(fp):
    """Body roll / pitch so the 3 lowest feet sit on the floor (tricks and poses)."""
    order = np.argsort(fp[:, 2])
    a, b, c = fp[order[:3]]
    n = np.cross(b - a, c - a)
    if np.linalg.norm(n) < 1e-6:
        return 0.0, 0.0
    if n[2] < 0:
        n = -n
    n /= np.linalg.norm(n)
    rest = fp[order[3]]
    if np.dot(rest - a, n) < -0.5:          # the 4th foot would go through the floor: use the 4-foot fit
        A = np.c_[fp[:, 0], fp[:, 1], np.ones(4)]
        cx, cy, _ = np.linalg.lstsq(A, fp[:, 2], rcond=None)[0]
        n = np.array([-cx, -cy, 1.0])
        n /= np.linalg.norm(n)
    roll = math.degrees(math.atan2(n[1], n[2]))
    pitch = -math.degrees(math.atan2(n[0], math.hypot(n[1], n[2])))
    return clamp(roll, -10, 10), clamp(pitch, -30, 30)


# ============================================================================ simulation
class Plane:
    """A flat obstacle facing the dog: a wall, or the palm of a hand (narrow)."""

    def __init__(self, p, heading, half_w):
        self.p = np.asarray(p, float)
        self.n = np.array([-math.cos(heading), -math.sin(heading), 0.0])     # faces the dog
        self.u = np.array([-self.n[1], self.n[0], 0.0])
        self.half_w = half_w

    def distance_cm(self, sensor, dirv):
        cosang = -float(np.dot(dirv, self.n))
        if cosang < math.cos(math.radians(15)):
            return 400
        dd = float(np.dot(sensor - self.p, self.n)) / cosang
        if dd <= 0:
            return 400
        hit = sensor + dirv * dd
        if abs(float(np.dot(hit - self.p, self.u))) > self.half_w:
            return 400
        return dd / 10.0

    def wall_tris(self, wlen=600.0, thick=30.0, hgt=120.0):
        c = self.p - self.n * thick / 2
        b = g.box(-thick / 2, thick / 2, -wlen / 2, wlen / 2, 0, hgt)
        ang = math.degrees(math.atan2(self.n[1], self.n[0]))
        return pr.prepare(xf(tri(b), (g.rot_z(ang), np.array([c[0], c[1], 0.0]))), (255, 183, 77), "matte", False)


_HAND = None


def hand_item(p, n, z0):
    """A simple hand (palm + fingers + thumb) and forearm, palm facing the dog, bottom at height z0."""
    global _HAND
    if _HAND is None:
        _HAND = pr.prepare(_hand_mesh(), SKIN, "skin", True, 50)
    ang = math.degrees(math.atan2(n[1], n[0]))
    return pr.xf_item(_HAND, (g.rot_z(ang), np.array([p[0], p[1], z0 + 38.0])))


def _hand_mesh():
    S = Manifold.sphere
    parts = [Manifold.batch_hull([S(7, 24).translate((0, y, z)) for y in (-29, 29) for z in (6, 72)]),      # palm
             Manifold.batch_hull([S(6.5, 24).translate((0, y, z)) for y in (-31, 31) for z in (80, 300)])]   # forearm
    for k, y in enumerate((-25, -8.5, 8.5, 25)):                                    # fingers hang down
        tip = -36 + 6 * abs(k - 1.5)
        parts.append(Manifold.batch_hull([S(6.2, 20).translate((0, y, 4)), S(5.6, 20).translate((0, y, tip))]))
    parts.append(Manifold.batch_hull([S(6, 20).translate((0, 34, 30)), S(5.5, 20).translate((0, 52, 22))]))  # thumb
    return g.union(parts)


def hand_distance_along(t):
    """How far the hand is from where it first came down (mm, along the dog's heading)."""
    pts = [(T_HAND, 0.0), (55.6, 0.0), (58.4, 300.0), (60.4, 300.0), (61.0, 150.0), (T_END, 150.0)]
    for (t0, d0), (t1, d1) in zip(pts, pts[1:]):
        if t <= t1:
            return d0 + (d1 - d0) * ease_io((t - t0) / (t1 - t0))
    return pts[-1][1]


def sensor_world(R, tpos, pan):
    p = g.pt(g.T_head(pan), (g.HEAD_XF, 0.0, g.EYE_Z))
    dvec = R @ (g.rot_z(pan) @ np.array([1.0, 0, 0]))
    dvec[2] = 0
    return R @ p + tpos, dvec / np.linalg.norm(dvec)


def simulate():
    """Run the firmware at 50 Hz; returns per-tick state and the obstacles."""
    fw = Firmware()
    cmds = sorted(COMMANDS, key=lambda c: c[0])
    ci = 0
    yaw, xy = 0.0, np.zeros(2)
    roll = pitch = 0.0
    phi = 0.0
    prev = None
    ticks, wall, hand0 = [], None, None
    n = int(T_END * 1000 / TICK) + 2
    R, tpos, pan = np.eye(3), np.array([0, 0, -g.Z_GROUND]), 0.0
    for k in range(n):
        tnow = k * TICK / 1000.0
        while ci < len(cmds) and cmds[ci][0] <= tnow + 1e-9:
            fw.handle(cmds[ci][1])
            ci += 1
        sensor, dvec = sensor_world(R, tpos, pan)
        if wall is None and tnow >= T_WALL:                  # a wall straight ahead
            hd = np.array([math.cos(yaw), math.sin(yaw)])
            wall = Plane((*(xy + hd * 430.0), 0.0), yaw, 300.0)
        if hand0 is None and tnow >= T_HAND:                 # a hand 25 cm in front of the eyes
            hand0 = (sensor[:2] + dvec[:2] * 250.0, yaw)
        dist = 400
        if wall is not None and tnow < 52.8:
            dist = wall.distance_cm(sensor, dvec)
        hand = None
        if hand0 is not None:
            hd = np.array([math.cos(hand0[1]), math.sin(hand0[1])])
            hand = Plane((*(hand0[0] + hd * hand_distance_along(tnow)), 0.0), hand0[1], 45.0)
            if tnow > T_HAND + 0.4:
                dist = min(dist, hand.distance_cm(sensor, dvec))
        joints, pan = fw.tick(dist)
        if fw.wag:
            phi = (phi + 360.0 * TAIL_REV_S * TICK / 1000.0) % 360.0
        fp = feet(joints)
        r_t, p_t = (0.0, 0.0) if fw.walking else tilt_for(fp)
        roll += (r_t - roll) * 0.3
        pitch += (p_t - pitch) * 0.3
        Rt = rot_y(pitch) @ rot_x(roll)
        ft = fp @ Rt.T
        low = min(ft[:, 2].min(), (BELLY @ Rt.T)[:, 2].min())
        contact = ft[:, 2] < low + 1.5
        if prev is not None:                                 # contact feet stay put on the floor
            pft, pc = prev
            both = contact & pc
            if both.any():
                Ry = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
                Bw = pft[both][:, :2] @ Ry.T + xy
                A = ft[both][:, :2]
                if both.sum() >= 2:
                    ca, cb = A.mean(0), Bw.mean(0)
                    a0, b0 = A - ca, Bw - cb
                    yaw = math.atan2(float(np.sum(a0[:, 0] * b0[:, 1] - a0[:, 1] * b0[:, 0])),
                                     float(np.sum(a0[:, 0] * b0[:, 0] + a0[:, 1] * b0[:, 1])))
                    Ry = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
                    xy = cb - Ry @ ca
                else:
                    xy = Bw[0] - Ry @ A[0]
        prev = (ft, contact)
        R = g.rot_z(math.degrees(yaw)) @ Rt
        tpos = np.array([xy[0], xy[1], -low])
        ticks.append(dict(j=joints, pan=pan, phi=phi, R=R, t=tpos, dist=fw.dist, mode=fw.mode,
                          bark=any(0 <= fw.now - b < 450 for b in fw.barks[1:]),
                          hand=None if hand is None else (hand.p.copy(), -hand.n)))
    return ticks, wall


# ============================================================================ camera + raster
def cam_at(t):
    for (t0, a0, e0, s0), (t1, a1, e1, s1) in zip(CAM, CAM[1:]):
        if t <= t1:
            s = ease_io((t - t0) / (t1 - t0))
            return a0 + (a1 - a0) * s, e0 + (e1 - e0) * s, s0 + (s1 - s0) * s
    return CAM[-1][1:]


def camera_centres(ticks, wall):
    """Smoothly follow the dog (and frame the wall / the hand in those scenes).
    Returns (centre, heading deg) per tick: camera azimuths in CAM are relative to the dog's heading."""
    out, c, h, prev = [], None, 0.0, 0.0
    for k, tk in enumerate(ticks):
        t = k * TICK / 1000.0
        target = tk["t"] + np.array([0, 0, -tk["t"][2] + 60.0])
        if t < 4.4:                                        # intro: keep the flying parts clear of the title card
            target = target + np.array([0, 0, 25.0 * (1 - ease_io((t - 3.2) / 1.2))])
        if wall is not None and T_WALL <= t <= 52.6:
            target = target * 0.7 + np.array([wall.p[0], wall.p[1], 60.0]) * 0.3
        if tk["hand"] is not None and T_HAND <= t < 63.2:
            hp = tk["hand"][0]
            target = target * 0.7 + np.array([hp[0], hp[1], 60.0]) * 0.3
        c = target if c is None else c + (target - c) * 0.05
        yaw = math.degrees(math.atan2(tk["R"][1, 0], tk["R"][0, 0]))
        yaw = prev + ((yaw - prev + 180.0) % 360.0 - 180.0)          # unwrap
        prev = yaw
        if not (wall is not None and T_WALL <= t <= 52.6):           # the camera stays put while it avoids the wall
            h += (yaw - h) * 0.03
        out.append((c, h))
    return out


def floor_tris(centre, reach=760.0):
    """Checkered floor tiles (top faces only) around the camera centre."""
    out_a, out_b = [], []
    i0, i1 = int(math.floor((centre[0] - reach) / TILE)), int(math.ceil((centre[0] + reach) / TILE))
    j0, j1 = int(math.floor((centre[1] - reach) / TILE)), int(math.ceil((centre[1] + reach) / TILE))
    for i in range(i0, i1):
        for j in range(j0, j1):
            xa, xb, ya, yb = i * TILE, (i + 1) * TILE, j * TILE, (j + 1) * TILE
            q = np.array([[[xa, ya, 0], [xb, ya, 0], [xb, yb, 0]], [[xa, ya, 0], [xb, yb, 0], [xa, yb, 0]]], float)
            (out_a if (i + j) % 2 else out_b).append(q)
    return [pr.prepare(np.concatenate(out_a), TILE_A, "matte", False),
            pr.prepare(np.concatenate(out_b), TILE_B, "matte", False)]


# ============================================================================ overlays
def font(path, size):
    try:
        return ImageFont.truetype(path, size)
    except OSError:
        return ImageFont.load_default()


F_BIG, F_MID, F_SUB, F_CHIP, F_SMALL = (font(FONT_B, 62), font(FONT_B, 34), font(FONT_R, 22), font(FONT_B, 26),
                                        font(FONT_R, 18))


def caption_at(t):
    cur = None
    for c in CAPTIONS:
        if t >= c[0]:
            cur = c
    return cur


def overlay(img, t, tk):
    im = img.convert("RGBA")
    lay = Image.new("RGBA", im.size, (0, 0, 0, 0))
    d = ImageDraw.Draw(lay)
    d.rectangle([0, 0, W, 6], fill=ACCENT + (255,))
    d.text((W - 24, H - 22), "NAFSAN DOG R1", font=F_SMALL, fill=(84, 110, 122, 230), anchor="rs")
    if t < 5.0 or t > 63.8:                                     # title cards
        a = int(255 * clamp(min((t - 0.2) / 0.6, (4.8 - t) / 0.4) if t < 5.0 else (t - 63.8) / 0.6, 0, 1))
        if a > 0:
            y0 = H - 250 if t < 5.0 else 36                    # intro card at the bottom, outro card at the top
            d.rounded_rectangle([40, y0, 760, y0 + 152 + (44 if t < 5.0 else 0)], 16, fill=(255, 255, 255, int(a * 0.85)))
            d.text((70, y0 + 16), "NAFSAN", font=F_SUB, fill=ACCENT + (a,))
            d.text((66, y0 + 38), "DOG R1", font=F_BIG, fill=INK + (a,))
            sub = ("3D-printed Arduino robot dog" if t < 5.0 else
                   "Arduino Nano  ·  9 servos  ·  TT-motor tail  ·  HC-05  ·  HC-SR04  ·  Android app")
            d.text((70, y0 + 114), sub, font=F_SUB if t < 5.0 else F_SMALL, fill=(84, 110, 122, a))
            if t < 5.0:
                b = int(a * clamp((t - 0.9) / 0.4, 0, 1))
                d.text((70, y0 + 152), "15 printed parts  ·  2 beds of 200 × 200 mm  ·  no supports",
                       font=F_SMALL, fill=INK + (b,))
    else:
        c = caption_at(t)
        if c and c[2]:
            a = int(255 * clamp((t - c[0]) / 0.35, 0, 1))
            x = 40
            wid = (d.textlength(c[1], font=F_CHIP) + 46 if c[1] else 0) + d.textlength(c[2], font=F_MID)
            if c[3]:
                wid = max(wid, d.textlength(c[3], font=F_SUB))
            d.rounded_rectangle([26, 28, 54 + wid, 146 if c[3] else 104], 14, fill=(255, 255, 255, int(a * 0.8)))
            if c[1]:
                tw = d.textlength(c[1], font=F_CHIP)
                d.rounded_rectangle([x, 40, x + tw + 30, 92], 10, fill=ACCENT + (a,))
                d.text((x + 15, 66), c[1], font=F_CHIP, fill=(255, 255, 255, a), anchor="lm")
                x += tw + 46
            d.text((x, 66), c[2], font=F_MID, fill=INK + (a,), anchor="lm")
            if c[3]:
                d.text((40, 112), c[3], font=F_SUB, fill=(84, 110, 122, a))
        if tk["mode"] in ("AVOID", "FOLLOW"):
            dist = tk["dist"]
            txt = f"Eyes  {dist:.0f} cm" if dist < 400 else "Eyes  -- cm"
            d.rounded_rectangle([W - 250, 40, W - 40, 88], 10, fill=(38, 50, 56, 220))
            d.text((W - 145, 64), txt, font=F_CHIP, fill=(255, 255, 255, 255), anchor="mm")
    if tk["bark"] and t > 1.0:
        d.text((W - 145, 126), "WOOF!", font=F_MID, fill=ACCENT + (255,), anchor="mm")
    return Image.alpha_composite(im, lay).convert("RGB")


# ============================================================================ frames
_M = _TICKS = _WALL = _CENTRES = _KIT = None
LIGHT = (0.30, -0.50, 0.81)
KIT_T = 4.0                            # the video opens with the electronics kit for this long
KIT_PNG = os.path.join(g.HERE, "_kit_frame.png")


def _init(ticks, wall, centres):
    global _M, _TICKS, _WALL, _CENTRES, _KIT
    _M, _TICKS, _WALL, _CENTRES = Model(), ticks, wall, centres
    _KIT = Image.open(KIT_PNG).convert("RGB") if os.path.exists(KIT_PNG) else None


def sim_frame(t):
    k = min(int(round(t * 1000 / TICK)), len(_TICKS) - 1)
    tk = _TICKS[k]
    az, el, sc = cam_at(t)
    centre, heading = _CENTRES[k]
    az += heading
    robot = _M.robot(tk["j"], tk["pan"], tk["phi"], (tk["R"], tk["t"]), t=t)
    casters = list(robot)
    if _WALL is not None and T_WALL <= t < 52.8:
        casters.append(_WALL.wall_tris())
    if tk["hand"] is not None:
        drop = 260.0 * (1 - ease_io((t - T_HAND) / 0.5)) + 400.0 * ease_io((t - 63.0) / 0.9)   # comes down, then goes
        p, nrm = tk["hand"]
        casters.append(hand_item(p, nrm, 20.0 + drop))
    img = pr.render(casters, az, el, sc * RS, centre, int(W * RS), int(H * RS), ss=1, light=LIGHT, shadow_res=0.45,
                    shadow_soft=2.2, bg_top=BG_TOP, bg_bot=BG_BOT, shadow_samples=7,
                    floor=dict(a=TILE_A, b=TILE_B, tile=TILE, reach=1100.0))
    return Image.fromarray(img).resize((W, H), Image.LANCZOS), tk


def kit_frame(tv):
    """Slow zoom over the electronics kit picture."""
    z = 1.0 + 0.05 * tv / KIT_T
    w, h = W / z, H / z
    x0, y0 = (W - w) / 2, (H - h) / 2 + 10 * tv / KIT_T
    im = _KIT.resize((W, H), Image.LANCZOS, box=(x0, y0, x0 + w, y0 + h))
    lay = Image.new("RGBA", im.size, (0, 0, 0, 0))
    d = ImageDraw.Draw(lay)
    a = int(255 * clamp(tv / 0.5, 0, 1))
    d.rectangle([0, 0, W, 6], fill=ACCENT + (255,))
    d.rounded_rectangle([26, H - 126, 720, H - 24], 14, fill=(255, 255, 255, int(a * 0.88)))
    d.text((44, H - 118), "The electronics kit", font=F_MID, fill=INK + (a,))
    d.text((46, H - 68), "Arduino Nano  ·  9 servos  ·  TT motor  ·  HC-05  ·  HC-SR04", font=F_SUB, fill=(84, 110, 122, a))
    return Image.alpha_composite(im.convert("RGBA"), lay).convert("RGB")


def render_frame(args):
    fi, path = args
    tv = fi / FPS
    if _KIT is not None and tv < KIT_T:
        out = kit_frame(tv)
        if tv > KIT_T - 0.6:                                    # cross-fade into the first robot frame
            im, tk = sim_frame(0.0)
            out = Image.blend(out, overlay(im, 0.0, tk), (tv - (KIT_T - 0.6)) / 0.6)
        out.save(path)
        return fi
    t = tv - (KIT_T if _KIT is not None else 0.0)
    im, tk = sim_frame(t)
    overlay(im, t, tk).save(path)
    return fi


def main():
    test = "--test" in sys.argv
    print("Simulating the firmware ...")
    ticks, wall = simulate()
    centres = camera_centres(ticks, wall)
    hits = [k for k, tk in enumerate(ticks) if tk["mode"] == "AVOID" and tk["dist"] < AVOID_CM]
    if hits:
        print(f"  auto avoid: wall seen at {hits[0] * TICK / 1000:.1f} s")
    p = ticks[int(12.0 * 50)]["t"] - ticks[int(7.5 * 50)]["t"]
    print(f"  trot forward: {np.linalg.norm(p[:2]) / 4.5:.0f} mm/s")
    nf = int((T_END + KIT_T) * FPS)
    if not os.path.exists(KIT_PNG):
        print("Rendering the electronics kit picture ...")
        import kit_photo
        kit_photo.make_image(W, H, title=False).save(KIT_PNG)
    if test:
        out = os.path.join(g.IMG_DIR, "anim_test")
        os.makedirs(out, exist_ok=True)
        sel = [float(s) for s in sys.argv[sys.argv.index("--test") + 1:]] or \
              [0.5, 2.4, 4.4, 5.6, 9.0, 13.5, 17.5, 21.5, 24.5, 27.5, 30.5, 34.0, 37.0, 40.5, 44.6, 47.5, 54.5,
               57.5, 61.5, 66.0]
        jobs = [(int(round((s + KIT_T) * FPS)), os.path.join(out, f"t_{s:05.1f}s.png")) for s in sel]
    else:
        shutil.rmtree(FRAMES, ignore_errors=True)
        os.makedirs(FRAMES)
        jobs = [(f, os.path.join(FRAMES, f"f_{f:05d}.png")) for f in range(nf)]
    print(f"Rendering {len(jobs)} frames ...")
    with mp.Pool(max(1, os.cpu_count() - 1), initializer=_init, initargs=(ticks, wall, centres)) as pool:
        for n, _ in enumerate(pool.imap_unordered(render_frame, jobs, chunksize=4)):
            if n % 60 == 0:
                print(f"  {n}/{len(jobs)}", flush=True)
    if test:
        return
    print("Encoding ...")
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(FPS), "-i", os.path.join(FRAMES, "f_%05d.png"),
                    "-c:v", "libx264", "-preset", "slow", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
                    OUT_MP4], check=True)
    # short GIF preview (trot with the tail wagging) for the README
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-ss", f"{7.6 + KIT_T:.1f}", "-t", "4.4", "-i", OUT_MP4, "-vf",
                    "fps=15,scale=560:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=96[p];[b][p]paletteuse",
                    OUT_GIF], check=True)
    shutil.rmtree(FRAMES, ignore_errors=True)
    os.remove(KIT_PNG)
    print("wrote", OUT_MP4, f"({os.path.getsize(OUT_MP4) / 1e6:.1f} MB)")
    print("wrote", OUT_GIF, f"({os.path.getsize(OUT_GIF) / 1e6:.1f} MB)")


if __name__ == "__main__":
    main()
