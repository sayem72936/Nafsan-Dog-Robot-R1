#!/usr/bin/env python3
"""NAFSAN DOG R1 - combined print beds for a 200 x 200 mm printer bed.

  BED 1  chassis (open side up) + roof cover (flat) + 4 shins
  BED 2  head (face down) + 4 thighs + tail (lever down) + tail crank

Every part is in its print orientation (no supports needed). Parts are at least GAP mm apart
(measured on the real shapes' bounding boxes) and the whole layout stays inside 190 x 190 mm
(5 mm margin). Also writes each single part to STL/single_parts/ for reprints or smaller beds.

Run: python bed_layouts.py   ->  ../STL/*.stl and ../Images/bed_*.png
"""
import os
import shutil

import dog_generator as g

BED, MARGIN, GAP = 200.0, 5.0, 8.0
OUT = os.path.join(g.ROOT, "STL")
SINGLE = os.path.join(OUT, "single_parts")


def place(m, x0, y0):
    bb = m.bounding_box()
    return m.translate((x0 - bb[0], y0 - bb[1], -bb[2]))


def size(m):
    bb = m.bounding_box()
    return bb[3] - bb[0], bb[4] - bb[1], bb[5] - bb[2]


def check(name, parts, bed=None):
    bed = bed or BED
    for i in range(len(parts)):
        for j in range(i + 1, len(parts)):
            (na, a), (nb, b) = parts[i], parts[j]
            a, b = a.bounding_box(), b.bounding_box()
            gap = max(b[0] - a[3], a[0] - b[3], b[1] - a[4], a[1] - b[4])
            assert gap >= GAP - 0.01, f"{name}: {na} and {nb} only {gap:.1f} mm apart"
    allb = g.union([p for _, p in parts]).bounding_box()
    w, d, h = allb[3] - allb[0], allb[4] - allb[1], allb[5] - allb[2]
    assert w <= bed - 2 * MARGIN and d <= bed - 2 * MARGIN, f"{name}: {w:.0f} x {d:.0f} mm is too big"
    assert abs(allb[2]) < 1e-6, f"{name}: not on the bed"
    print(f"  {name}: {len(parts)} parts, layout {w:.0f} x {d:.0f} x {h:.0f} mm, parts >= {GAP:.0f} mm apart  OK")
    return w, d, h


def centre(parts):
    bb = g.union([p for _, p in parts]).bounding_box()
    dx, dy = -(bb[0] + bb[3]) / 2, -(bb[1] + bb[4]) / 2
    return [(n, p.translate((dx, dy, 0))) for n, p in parts]


def render_bed(parts, colours, path):
    plate = g.box(-BED / 2, BED / 2, -BED / 2, BED / 2, -1.2, -0.2)
    g.render([(plate, (95, 130, 175))] + [(p, colours[n.split()[0]]) for n, p in parts], path,
             az=-35, el=50, W=1200, Hh=900)


def print_parts():
    """Each printed part in its print orientation, standing on z = 0."""
    hd = g.head().rotate((0, 90, 0))           # face (+x) down on the bed
    return {
        "chassis": g.chassis(),
        "cover": g.cover().translate((0, 0, -g.WALL_H)),
        "head": hd.translate((0, 0, -hd.bounding_box()[2])),
        "thigh": g.flip_z(g.thigh()),
        "shin": g.flip_z(g.shin()),
        "crank": g.crank().translate((0, 0, -g.CRANK_Z0)),
        "tail": g.tail().translate((0, 0, -g.LEVER_Z0)),
    }


def main():
    os.makedirs(SINGLE, exist_ok=True)
    P = print_parts()
    print("Single parts:")
    for n, fn in (("chassis", "DOG_01_chassis_x1.stl"), ("cover", "DOG_02_roof_cover_x1.stl"),
                  ("head", "DOG_03_head_x1_face_down.stl"), ("thigh", "DOG_04_thigh_x4.stl"),
                  ("shin", "DOG_05_shin_x4.stl"), ("crank", "DOG_06_tail_crank_x1.stl"),
                  ("tail", "DOG_07_tail_x1.stl")):
        g.save_stl(P[n], fn, SINGLE)

    half = (BED - 2 * MARGIN) / 2
    shin_r = P["shin"].rotate((0, 0, 90))
    # ---- BED 1: chassis above the cover on the left, 4 shins (2 x 2) on the right
    cw, cd, _ = size(P["chassis"])
    sw, sd, _ = size(shin_r)
    y0 = -(2 * cd + GAP) / 2
    bed1 = [("cover", place(P["cover"], -half, y0)),
            ("chassis", place(P["chassis"], -half, y0 + cd + GAP))]
    for i in range(4):
        bed1.append((f"shin {i + 1}", place(shin_r, -half + cw + GAP + (i % 2) * (sw + GAP),
                                            y0 + (i // 2) * (sd + GAP))))
    # ---- BED 2: head on the left, 4 thighs stacked in the middle, tail under them, crank beside the head
    hw, hdp, _ = size(P["head"])
    tw, td, _ = size(P["thigh"])
    lw, ld, _ = size(P["tail"])
    ld = max(ld, size(P["crank"])[1])                 # bottom row: crank + tail
    y0 = -(4 * td + 4 * GAP + ld) / 2
    bed2 = [("head", place(P["head"], -half, y0 + ld + GAP)),
            ("crank", place(P["crank"], -half, y0)),
            ("tail", place(P["tail"], -half + hw + GAP, y0))]
    for i in range(4):
        bed2.append((f"thigh {i + 1}", place(P["thigh"], -half + hw + GAP, y0 + ld + GAP + i * (td + GAP))))

    colours = {"chassis": g.DARK, "cover": g.ORANGE, "shin": g.ORANGE, "head": g.ORANGE, "thigh": g.DARK,
               "crank": g.DARK, "tail": g.ORANGE}
    print("Print beds:")
    for name, parts, stl, png in (
            ("BED 1", bed1, "NAFSAN_DOG_BED_1_chassis_cover_4shins.stl", "bed_1_layout.png"),
            ("BED 2", bed2, "NAFSAN_DOG_BED_2_head_4thighs_tail_crank.stl", "bed_2_layout.png")):
        parts = centre(parts)
        check(name, parts)
        g.save_stl(g.union([p for _, p in parts]), stl, OUT)
        render_bed(parts, colours, os.path.join(g.IMG_DIR, png))
    shutil.copy2(os.path.join(g.IMG_DIR, "dog_iso.png"), os.path.join(OUT, "preview_finished_robot.png"))
    for f in ("bed_1_layout.png", "bed_2_layout.png"):
        shutil.copy2(os.path.join(g.IMG_DIR, f), os.path.join(OUT, "preview_" + f))


if __name__ == "__main__":
    main()
