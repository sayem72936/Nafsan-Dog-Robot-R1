#!/usr/bin/env python3
"""NAFSAN DOG R1 - 2D design sheet: top / side / front / rear views to scale with dimensions,
plus an inside view (roof removed) and the underside, with every part numbered.

Run:  python design_sheet.py      (needs manifold3d, numpy, pillow and Google Chrome or Edge for PNG export)
Writes Images/dog_2D_design_sheet.svg and .png, plus each view as its own PNG (Images/2D/).
"""
import base64
import os
import subprocess

import numpy as np
from PIL import Image

import check_fit as cf
import dog_generator as g

IMG = g.IMG_DIR
VIEWS = os.path.join(IMG, "2D")
S = 2.6            # pixels per mm in the 2D views
M = 20             # margin around each view (px)
SHEET_W = 2800
BG = (255, 255, 255)
CHROME = [r"C:\Program Files\Google\Chrome\Application\chrome.exe",
          r"C:\Program Files (x86)\Google\Chrome\Application\chrome.exe",
          r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe"]
PIN = {"FL": ("D2", "D3"), "FR": ("D4", "D5"), "RL": ("D6", "D7"), "RR": ("D8", "D9")}


def main():
    os.makedirs(VIEWS, exist_ok=True)
    print("Building assembly ...")
    full = g.assembly_items()
    inside = g.assembly_items(cover_on=False)
    bb = g.union([m for m, _ in full]).bounding_box()      # xmin ymin zmin xmax ymax zmax
    x0, y0, z0, x1, y1, z1 = bb
    GZ = g.Z_GROUND
    L, Wd = x1 - x0, y1 - y0
    H_all = z1 - GZ
    print(f"Overall {L:.0f} x {Wd:.0f} x {H_all:.0f} mm")

    print("Rendering 2D views ...")
    views = {
        "top":    (full, dict(az=-90, el=89.95)),     # front to the right, left side up
        "side":   (full, dict(az=-90, el=0)),         # right-hand side, front to the right
        "front":  (full, dict(az=0, el=0)),
        "rear":   (full, dict(az=180, el=0)),
        "inside": (inside, dict(az=-90, el=89.95)),   # roof removed
        "under":  (full, dict(az=-90, el=-89.95)),    # from below, front to the right
    }
    size, cam = {}, {}
    for name, (items, v) in views.items():
        size[name] = g.render(items, os.path.join(VIEWS, f"dog_2D_{name}.png"), bg=BG, px_per_mm=S, margin=M, **v)
        cam[name] = dict(g.LAST_VIEW)
    iso_w, iso_h = 1230, 560
    g.render(full, os.path.join(VIEWS, "dog_2D_iso.png"), az=-58, el=22, W=iso_w, Hh=iso_h, bg=BG, fill=0.95)

    # ---------------------------------------------------------------- layout
    row1 = 150
    row2 = row1 + max(size["top"][1], size["inside"][1]) + 90
    col2 = 80 + max(size["top"][0], size["side"][0]) + 90
    pos = {"top": (80, row1), "inside": (col2, row1), "side": (80, row2), "under": (col2, row2)}
    fx = col2 + max(size["inside"][0], size["under"][0]) + 110
    ISO = (fx, 110)
    frow = ISO[1] + iso_h + 70
    pos["front"] = (fx + 20, frow)
    pos["rear"] = (fx + 20 + size["front"][0] + 120, frow)
    list_y = max(row2 + max(size["side"][1], size["under"][1]) + 90, frow + size["front"][1] + 90)
    SHEET_H = list_y + 300

    out = []
    e = out.append

    def t(x, y, s, size=16, anchor="middle", weight="normal", fill="#263238"):
        e(f'<text x="{x:.1f}" y="{y:.1f}" font-family="Segoe UI, Arial" font-size="{size}" '
          f'font-weight="{weight}" fill="{fill}" text-anchor="{anchor}" dominant-baseline="middle">{s}</text>')

    def dim_h(xa, xb, y, label, ext_from=None, w=92):
        if ext_from is not None:
            for x in (xa, xb):
                e(f'<line x1="{x:.1f}" y1="{ext_from:.1f}" x2="{x:.1f}" y2="{y + (6 if y > ext_from else -6):.1f}" '
                  f'stroke="#90a4ae" stroke-width="1" stroke-dasharray="4 3"/>')
        e(f'<line x1="{xa:.1f}" y1="{y:.1f}" x2="{xb:.1f}" y2="{y:.1f}" stroke="#e65100" stroke-width="1.8" '
          f'marker-start="url(#a)" marker-end="url(#a)"/>')
        e(f'<rect x="{(xa + xb) / 2 - w / 2:.1f}" y="{y - 12:.1f}" width="{w}" height="24" fill="#fff"/>')
        t((xa + xb) / 2, y, label, 17, weight="bold", fill="#e65100")

    def dim_v(ya, yb, x, label, ext_from=None, h=88):
        if ext_from is not None:
            for y in (ya, yb):
                e(f'<line x1="{ext_from:.1f}" y1="{y:.1f}" x2="{x + (6 if x > ext_from else -6):.1f}" y2="{y:.1f}" '
                  f'stroke="#90a4ae" stroke-width="1" stroke-dasharray="4 3"/>')
        e(f'<line x1="{x:.1f}" y1="{ya:.1f}" x2="{x:.1f}" y2="{yb:.1f}" stroke="#e65100" stroke-width="1.8" '
          f'marker-start="url(#a)" marker-end="url(#a)"/>')
        hh = min(h, abs(yb - ya) - 14)
        e(f'<rect x="{x - 14:.1f}" y="{(ya + yb) / 2 - hh / 2:.1f}" width="28" height="{hh:.1f}" fill="#fff"/>')
        e(f'<text x="{x:.1f}" y="{(ya + yb) / 2:.1f}" font-family="Segoe UI, Arial" font-size="17" font-weight="bold" '
          f'fill="#e65100" text-anchor="middle" dominant-baseline="middle" '
          f'transform="rotate(-90 {x:.1f} {(ya + yb) / 2:.1f})">{label}</text>')

    def P(view, x, y, z):
        """Robot point (mm) -> sheet pixel, exact for every view."""
        c = cam[view]
        p = np.array([x, y, z], float)
        px, py = pos[view]
        return (px + float(p @ c["r"]) * c["scale"] + c["off"][0],
                py + c["H"] - (float(p @ c["u"]) * c["scale"] + c["off"][1]))

    def centre_line(xa, ya, xb, yb):
        e(f'<line x1="{xa:.1f}" y1="{ya:.1f}" x2="{xb:.1f}" y2="{yb:.1f}" stroke="#1e88e5" stroke-width="1" '
          f'stroke-dasharray="10 4 2 4"/>')

    e(f'<svg xmlns="http://www.w3.org/2000/svg" width="{SHEET_W}" height="{SHEET_H}" viewBox="0 0 {SHEET_W} {SHEET_H}">')
    e('<defs><marker id="a" viewBox="0 0 10 10" refX="5" refY="5" markerWidth="9" markerHeight="9" '
      'orient="auto-start-reverse"><path d="M0,1 L10,5 L0,9 z" fill="#e65100"/></marker></defs>')
    e(f'<rect width="{SHEET_W}" height="{SHEET_H}" fill="#fff"/>')
    e(f'<rect x="12" y="12" width="{SHEET_W - 24}" height="{SHEET_H - 24}" fill="none" stroke="#37474f" stroke-width="2"/>')
    t(40, 54, "NAFSAN DOG R1 — 2D Design Sheet", 36, "start", "bold", "#e65100")
    t(40, 92, "4-legged Bluetooth robot dog · Arduino Nano + expansion board · HC-05 · 9× SG90 / MG90S · HC-SR04 eyes · "
              f"TT-motor tail   —   views drawn to scale (1 mm = {S} px), standing pose, "
              "all dimensions in mm, numbers = parts list", 18, "start", "normal", "#546e7a")

    def b64(name):
        with open(os.path.join(VIEWS, f"dog_2D_{name}.png"), "rb") as f:
            return "data:image/png;base64," + base64.b64encode(f.read()).decode()

    for name, (px, py) in pos.items():
        w, h = size[name]
        e(f'<image href="{b64(name)}" x="{px}" y="{py}" width="{w}" height="{h}"/>')
    e(f'<image href="{b64("iso")}" x="{ISO[0]}" y="{ISO[1]}" width="{iso_w}" height="{iso_h}"/>')

    cap = {"top": "TOP VIEW   (front ▶)", "inside": "INSIDE — ROOF, HEAD AND TAIL REMOVED   (front ▶)",
           "side": "RIGHT SIDE VIEW   (front ▶)", "under": "UNDERSIDE   (front ▶)",
           "front": "FRONT VIEW", "rear": "REAR VIEW"}
    for name, (px, py) in pos.items():
        w, h = size[name]
        gap = 22 if name in ("top", "inside", "under") else 50
        t(px + w / 2, py + h + gap, cap[name], 19, weight="bold")
    t(ISO[0] + iso_w / 2, ISO[1] + iso_h + 10, "3D VIEW", 19, weight="bold")

    # ---- TOP view dimensions
    ax, ay = P("top", x0, y1, z1)
    bx, by = P("top", x1, y0, z1)
    dim_h(ax, bx, ay - 2, f"{L:.0f}")
    dim_v(ay, by, ax - 30, f"{Wd:.0f}", ext_from=ax)
    for hx in (-g.HIP_X, g.HIP_X):                                     # hip axes
        xa, ya = P("top", hx, y1, z1)
        _, yb = P("top", hx, y0, z1)
        centre_line(xa, ya + 10, xa, yb - 10)
    hx0, _ = P("top", -g.HIP_X, 0, z1)
    hx1, _ = P("top", g.HIP_X, 0, z1)
    dim_h(hx0, hx1, by + 2, f"hips {2 * g.HIP_X:.0f}", w=96)
    _, by0 = P("top", 0, g.BODY_Y, g.TOP)
    _, by1 = P("top", 0, -g.BODY_Y, g.TOP)
    dim_v(by0, by1, bx + 30, f"body {2 * g.BODY_Y:.0f}", ext_from=bx - 60, h=92)

    # ---- SIDE view dimensions
    sx0, sz1 = P("side", x0, 0, z1)
    sx1, sz0 = P("side", x1, 0, GZ)
    dim_v(sz1, sz0, sx0 - 30, f"{H_all:.0f}", ext_from=sx0 + 60)
    e(f'<line x1="{sx0 - 10:.1f}" y1="{sz0:.1f}" x2="{sx1 + 10:.1f}" y2="{sz0:.1f}" stroke="#78909c" stroke-width="1.5"/>')
    t(sx1 + 6, sz0 + 14, "ground", 13, "end", fill="#78909c")
    dim_h(sx0, sx1, sz0 + 32, f"{L:.0f}")
    _, hz = P("side", 0, 0, g.HIP_Z)
    dim_v(hz, sz0, sx1 + 30, f"{g.STAND_H:.0f}", ext_from=sx1 - 60, h=40)
    t(sx1 + 50, (hz + sz0) / 2 - 8, "hip", 13, "start", fill="#78909c")
    t(sx1 + 50, (hz + sz0) / 2 + 9, "height", 13, "start", fill="#78909c")
    bxx, bz = P("side", g.BATT_X, 0, -g.BATT[2])
    clear = -g.BATT[2] - GZ
    dim_v(bz, sz0, bxx, f"{clear:.0f}", h=26)
    t(bxx + 22, (bz + sz0) / 2, "clearance", 13, "start", fill="#78909c")

    # ---- FRONT view dimensions
    fx0, fz1 = P("front", 0, y1, z1)
    fx1, fz0 = P("front", 0, y0, GZ)
    dim_h(fx0, fx1, fz0 + 32, f"{Wd:.0f}", ext_from=fz0 - 10)
    sa, _ = P("front", 0, g.BODY_Y, 0)
    sbb, _ = P("front", 0, -g.BODY_Y, 0)
    _, ftop = P("front", 0, 0, g.TOP)
    dim_h(sa, sbb, fz1 - 26, f"body {2 * g.BODY_Y:.0f}", ext_from=ftop, w=96)

    # ---- numbered balloons (parts list below)
    def balloon(n, view, p, dx, dy):
        tx, ty = P(view, *p)
        bxx, byy = tx + dx, ty + dy
        e(f'<line x1="{tx:.1f}" y1="{ty:.1f}" x2="{bxx:.1f}" y2="{byy:.1f}" stroke="#fff" stroke-width="5"/>')
        e(f'<line x1="{tx:.1f}" y1="{ty:.1f}" x2="{bxx:.1f}" y2="{byy:.1f}" stroke="#37474f" stroke-width="1.8"/>')
        e(f'<circle cx="{tx:.1f}" cy="{ty:.1f}" r="4.5" fill="#37474f" stroke="#fff" stroke-width="1.5"/>')
        e(f'<circle cx="{bxx:.1f}" cy="{byy:.1f}" r="16" fill="#fff" stroke="#e65100" stroke-width="2.6"/>')
        t(bxx, byy + 1, str(n), 17, weight="bold", fill="#e65100")

    a1, k = g.STAND
    th = lambda leg, u, v=0.0, w=g.THIGH_OUT: tuple(g.pt(g.T_thigh(leg, a1), (u, v, w)))     # noqa: E731
    sh = lambda leg, u, v=0.0, w=g.SHIN_OUT: tuple(g.pt(g.T_shin(leg, a1, k), (u, v, w)))    # noqa: E731
    hd = lambda u, v, w: tuple(g.pt(g.T_head(0), (u, v, w)))                                  # noqa: E731
    zb = g.FLOOR_T + g.PAD_H + 1.6
    PARTS = [
        (1, "Chassis (printed, dark)", [("side", (-20, -g.BODY_Y, 36), -30, -60),
                                        ("inside", (-30, 26, g.FLOOR_T), -40, 70)]),
        (2, "Roof cover (printed, orange)", [("top", (-10, 22, g.TOP), -30, -60)]),
        (3, "Head (printed, orange)", [("top", hd(0, 10, g.HEAD_TOP), 50, -50),
                                       ("side", hd(-6, 0, g.HEAD_TOP - 6), -50, -40)]),
        (4, "HC-SR04 ultrasonic eyes", [("front", hd(g.HEAD_XF, -g.SR04_EYE_DY, g.EYE_Z), -80, -40)]),
        (5, "Neck servo SG90 (in the roof)", [("side", (g.X_NECK, -6, g.TOP + 4), 70, -30)]),
        (6, "Hip servo SG90 / MG90S ×4", [("inside", (g.HIP_X, -g.BODY_Y + 4, g.HIP_Z), 40, 60),
                                          ("side", (-g.HIP_X - 8, -g.BODY_Y, g.HIP_Z - 14), -60, 30)]),
        (7, "Thigh (printed) ×4", [("side", th("FR", g.L1 * 0.45), 60, -20),
                                   ("top", th("FR", g.L1 * 0.45), 30, 60)]),
        (8, "Knee servo SG90 / MG90S ×4", [("side", th("RR", g.L1 + 8, 0, 0), -70, 10)]),
        (9, "Shin (printed) ×4", [("side", sh("FR", g.L2 * 0.6), 60, 20),
                                  ("front", sh("FL", g.L2 * 0.9), -60, 20)]),
        (10, "Nano + expansion board", [("inside", (g.BOARD_CX - 14, 12, zb + 10), -50, -60)]),
        (11, "2 × 18650 battery holder", [("under", (g.BATT_X - 10, 10, -g.BATT[2]), 70, -60)]),
        (12, "5 V 3 A buck converter", [("under", ((g.BUCK[0] + g.BUCK[1]) / 2, 0, -6), 60, 50)]),
        (13, "TT gear motor (under the roof)", [("top", (g.X_SHAFT + 14, 0, g.TOP), 20, -75)]),
        (14, "Tail crank (printed)", [("top", (g.X_SHAFT, 6, g.CRANK_Z0 + 10), -60, 60)]),
        (15, "Tail (printed)", [("side", tuple(g.pt(g.T_lever(0), (-22, 0, g.LEVER_Z1 + 18))), -60, -20),
                                ("rear", tuple(g.pt(g.T_lever(0), (-28, 0, g.LEVER_Z1 + 24))), 60, -20)]),
        (16, "Rocker switch (roof)", [("top", (g.SWITCH[0], g.SWITCH[1], g.TOP + 2), 40, -60)]),
        (17, "Buzzer (optional)", [("inside", (g.BUZZER[0], g.BUZZER[1], g.FLOOR_T + 9), -40, 60)]),
        (18, "Velcro strap slots ×2", [("under", (g.BATT_X - 14, 22.75, 0), -80, -20)]),
        (19, "M3 × 10 cover screws ×4", [("top", (g.POSTS[1][0], g.POSTS[1][1], g.TOP + 2), 50, 40)]),
        (20, "Engraved NAFSAN / DOG R1 (roof)", [("top", (6, -19, g.TOP), -10, 62)]),
    ]
    for n, _name, spots in PARTS:
        for view, p, dx, dy in spots:
            balloon(n, view, p, dx, dy)

    # ---- parts list (bottom left)
    lx, ly = 80, list_y
    rows_per_col = 7
    ncol = (len(PARTS) + rows_per_col - 1) // rows_per_col
    e(f'<rect x="{lx}" y="{ly - 30}" width="{ncol * 330 + 20}" height="215" rx="8" fill="#f5f7f9" stroke="#cfd8dc" stroke-width="1.5"/>')
    t(lx + 18, ly - 10, "PARTS LIST  (HC-05 Bluetooth sits under the roof, not visible)", 16, "start", "bold", "#37474f")
    for i, (n, name, _s) in enumerate(PARTS):
        col, row = divmod(i, rows_per_col)
        ccx, cyy = lx + 30 + col * 330, ly + 20 + row * 23
        e(f'<circle cx="{ccx:.1f}" cy="{cyy:.1f}" r="9.5" fill="#fff" stroke="#e65100" stroke-width="1.8"/>')
        t(ccx, cyy + 1, str(n), 11.5, weight="bold", fill="#e65100")
        t(ccx + 18, cyy, name, 14.5, "start", "normal", "#37474f")

    # ---- notes / title block (bottom right)
    nx, ny = ISO[0], list_y - 30
    rows = [("Overall size", f"{L:.0f} × {Wd:.0f} × {H_all:.0f} mm standing (L × W × H)"),
            ("Hip axes", f"{2 * g.HIP_X:.0f} mm apart, {g.STAND_H:.0f} mm above the ground"),
            ("Legs", f"thigh {g.L1:.0f} mm + shin {g.L2:.0f} mm, knees point back"),
            ("Chassis", f"{2 * g.BODY_X:.0f} × {2 * g.BODY_Y:.0f} × {g.WALL_H:.0f} mm + {g.ROOF_T:.0f} mm roof"),
            ("Clearance", f"{clear:.0f} mm under the battery"),
            ("Head / tail", f"head turns ±{cf.PAN_RANGE[1]:.0f}°, tail wags ±{abs(g.tail_angle(90)):.0f}°")]
    e(f'<rect x="{nx}" y="{ny}" width="{iso_w}" height="110" rx="8" fill="#fff8f2" stroke="#ffcc80" stroke-width="1.5"/>')
    for i, (kk, v) in enumerate(rows):
        col = 0 if i < 3 else 1
        rx = nx + 20 + col * 600
        ry = ny + 24 + (i % 3) * 31
        t(rx, ry, kk, 15, "start", "bold", "#5d4037")
        t(rx + 120, ry, v, 15, "start", "normal", "#37474f")

    bx0, by0 = ISO[0], ny + 125
    e(f'<rect x="{bx0}" y="{by0}" width="{iso_w}" height="150" rx="8" fill="#fff8f2" stroke="#ffcc80" stroke-width="1.5"/>')
    t(bx0 + 18, by0 + 20, "SERVO MAP  ·  BRANDING (20)", 16, "start", "bold", "#e65100")
    pins = "  ·  ".join(f"{kk} hip {a} / knee {b}" for kk, (a, b) in PIN.items())
    notes = [f"Servo plugs on the S-V-G headers:  {pins}  ·  neck D10",
             "Eyes TRIG D11 / ECHO D12 · tail motor on a DRV8833 (IN1 A0, IN2 A2) · buzzer A1 · battery sense A6.",
             f"Joint limits (checked by check_fit.py): thigh {cf.HIP_RANGE[0]:.0f}° … +{cf.HIP_RANGE[1]:.0f}° "
             f"(rear ≤ {cf.REAR_HIP_MAX:.0f}°), knee {cf.KNEE_RANGE[0]:.0f}° … {cf.KNEE_RANGE[1]:.0f}°.",
             "All 4 thighs and all 4 shins are identical: no left / right versions. Fill the engraving with paint."]
    for i, s in enumerate(notes):
        t(bx0 + 22, by0 + 50 + i * 27, "•  " + s, 15, "start", "normal", "#37474f")
    e("</svg>")

    svg_path = os.path.join(IMG, "dog_2D_design_sheet.svg")
    with open(svg_path, "w", encoding="utf-8") as f:
        f.write("\n".join(out))
    print("  wrote", os.path.basename(svg_path), f"({SHEET_W} x {SHEET_H})")

    # ---------------------------------------------------------------- PNG via headless browser
    exe = next((c for c in CHROME if os.path.exists(c)), None)
    if not exe:
        print("  (no Chrome/Edge found - open the SVG in a browser instead)")
        return
    html = os.path.join(IMG, "_sheet.html")
    with open(html, "w", encoding="utf-8") as f:
        f.write(f"<html><body style='margin:0'><img src='dog_2D_design_sheet.svg' "
                f"width='{SHEET_W}' height='{SHEET_H}'></body></html>")
    tmp = os.path.join(IMG, "_sheet_full.png")
    subprocess.run([exe, "--headless=new", "--disable-gpu", "--hide-scrollbars", "--force-device-scale-factor=1",
                    "--allow-file-access-from-files", f"--window-size={SHEET_W + 40},{SHEET_H + 200}",
                    f"--screenshot={tmp}", "file:///" + html.replace("\\", "/")],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=120)
    Image.open(tmp).convert("RGB").crop((0, 0, SHEET_W, SHEET_H)).save(
        os.path.join(IMG, "dog_2D_design_sheet.png"), optimize=True)
    os.remove(tmp)
    os.remove(html)
    print("  wrote dog_2D_design_sheet.png")


if __name__ == "__main__":
    main()
