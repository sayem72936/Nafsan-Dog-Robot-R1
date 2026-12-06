#!/usr/bin/env python3
"""NAFSAN DOG R1 - "photo" of the electronics kit (all the bought electronic parts laid out on a desk).

Run:  python kit_photo.py   -> ../Images/dog_electronics_kit.png
Rendered from the detailed models in kit_models.py (true colours and sizes of the real parts).
"""
import os
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import dog_generator as g      # noqa: E402
import kit_models as k         # noqa: E402
import photo_render as pr      # noqa: E402

OUT = os.path.join(g.IMG_DIR, "dog_electronics_kit.png")
DESK = (232, 226, 216)
FONT_B = r"C:\Windows\Fonts\segoeuib.ttf"
FONT_R = r"C:\Windows\Fonts\segoeui.ttf"
AZ, EL = -90.0, 58.0


def desk(x0, x1, y0, y1):
    m = g.box(x0, x1, y0, y1, -3.0, 0.0)
    return pr.prepare(m, DESK, "matte", False)


def layout():
    """(items, labels). labels: (text, sub, anchor point under the part)."""
    items, labels = [], []

    def add(its, yaw, x, y, z=0.0, R=None):
        items.extend(k.place(its, k.T_of(yaw, x, y, z, R)))

    # back row: boards and modules
    yb = 112
    add(k.nano_shield(with_nano=False), 0, -168, yb)
    labels.append(("Nano I/O shield", "S-V-G headers", (-168, yb - 38)))
    add(k.nano(), 90, -112, yb)
    labels.append(("Arduino Nano", "ATmega328P", (-112, yb - 38)))
    sr = k.place(k.sr04(), (np.eye(3), np.array([0, 0, 1.6 + 1.4])))
    items.extend(k.place(sr, k.T_of(0, -62, yb - 10)))
    labels.append(("HC-SR04", "ultrasonic eyes", (-62, yb - 38)))
    add(k.hc05(), 0, -4, yb)
    labels.append(("HC-05", "Bluetooth", (-8, yb - 38)))
    add(k.buck(), 0, 42, yb)
    labels.append(("MP1584EN", "5 V buck, 3 A", (42, yb - 38)))
    add(k.rocker(), 0, 82, yb + 4)
    labels.append(("Rocker switch", "KCD1", (82, yb - 38)))
    add(k.buzzer(), 0, 116, yb + 4)
    labels.append(("Buzzer", "", (116, yb - 38)))
    add(k.battery_holder(), 0, 166, yb - 4)
    labels.append(("2 × 18650 + holder", "7.4 V", (166, yb - 38)))
    # middle + front rows: 8 MG90S + 1 SG90 (labels towards the camera), TT motor
    xs = [-160, -115, -70, -25]
    for x in xs:
        add(k.servo("MG90S", horn_ang=90), 0, x, 30)
        add(k.servo("MG90S", horn_ang=0), 0, x - 18, -34)
    labels.append(("8 × MG90S servo", "legs - metal gears", (-110, -62)))
    add(k.servo("SG90", horn_ang=90), 0, 30, 30)
    labels.append(("1 × SG90 servo", "neck", (22, 4)))
    add(k.tt_motor(), 0, 78, 30, g.TT_H / 2, k.rot_x(90))
    labels.append(("TT gear motor", "tail", (98, 4)))
    # screws and nuts (right of the TT motor)
    for j in range(4):
        add(k.screw_m3(10), 0, 172, 50 - j * 7)
    for j in range(2):
        add(k.screw_m3(25), 0, 172, 22 - j * 8)
    for j in range(2):
        add(k.nut_m3(), 0, 210, 46 - j * 10)
    labels.append(("M3 screws + nuts", "", (192, 4)))
    # front row: wires and small parts
    add(k.jumpers([(205, 32, 30), (34, 34, 36), (244, 196, 30), (40, 150, 70), (40, 100, 210), (236, 236, 236)],
                  length=100, bend=8), 0, 38, -40)
    labels.append(("Jumper wires", "Dupont F-F", (38, -62)))
    add(k.transistor(), 0, 118, -28)
    labels.append(("S8050", "", (118, -62)))
    add(k.diode(), 90, 138, -36)
    labels.append(("1N4007", "", (138, -78)))
    for j, (val, x) in enumerate((("1k", 154), ("1k", 162), ("2k", 170), ("10k", 178), ("10k", 186))):
        add(k.resistor(val), 90, x, -36)
    labels.append(("Resistors", "1k 1k 2k 10k 10k", (176, -62)))
    return items, labels


def make_image(W, H, title=True):
    items, labels = layout()
    items.append(desk(-500, 500, -400, 400))
    scale = W / 450.0
    centre = np.array([0.0, 22.0, 0.0])
    img = pr.render(items, AZ, EL, scale, centre, W, H, ss=2, light=(-0.35, -0.45, 0.85), shadow_res=0.25,
                    shadow_soft=1.4, bg_top=DESK, bg_bot=DESK, exposure=1.05)
    yy, xx = np.mgrid[0:H, 0:W]
    v = 1 - 0.14 * (((xx - W / 2) / (W / 2)) ** 2 + ((yy - H / 2) / (H / 2)) ** 2)
    im = Image.fromarray(np.clip(img.astype(float) * v[..., None], 0, 255).astype(np.uint8))
    d = ImageDraw.Draw(im)
    fs = W / 1100
    fb = ImageFont.truetype(FONT_B, int(15 * fs))
    fr = ImageFont.truetype(FONT_R, int(12.5 * fs))
    ft = ImageFont.truetype(FONT_B, int(26 * fs))
    for text, sub, p in labels:
        x, y = pr.project([(p[0], p[1], 0.0)], AZ, EL, scale, centre, W, H)[0]
        d.text((x, y), text, font=fb, fill=(38, 50, 56), anchor="mt")
        if sub:
            d.text((x, y + 17 * fs), sub, font=fr, fill=(96, 110, 120), anchor="mt")
    if title:
        d.text((24 * fs, 18 * fs), "NAFSAN DOG R1  -  electronics kit", font=ft, fill=(38, 50, 56))
        d.text((W - 24 * fs, H - 16 * fs), "rendered to scale from the real part sizes", font=fr,
               fill=(110, 110, 110), anchor="rb")
    return im


def main(test=False):
    W, H = (1100, 640) if test else (2200, 1280)
    im = make_image(W, H)
    path = os.path.join(g.IMG_DIR, "anim_test", "kit_test.png") if test else OUT
    os.makedirs(os.path.dirname(path), exist_ok=True)
    im.save(path, optimize=True)
    print("wrote", path)


if __name__ == "__main__":
    main("--test" in sys.argv)
