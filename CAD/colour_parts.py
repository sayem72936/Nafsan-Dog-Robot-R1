#!/usr/bin/env python3
"""NAFSAN DOG R1 - the printed parts sorted by filament colour (one print bed per colour = no filament swaps).

  ORANGE     roof cover + head + 4 shins + tail          -> STL/by_colour/ORANGE/
  DARK GREY  chassis + 4 thighs + tail crank             -> STL/by_colour/DARK_GREY/
  inlays     optional 2-colour details for multi-material printers (AMS / MMU / IDEX)
             -> STL/by_colour/multicolour_inlays/
             * roof text "NAFSAN / DOG R1"  (dark grey, fills the engraving in the orange cover)
             * nose + mouth on the head     (dark grey, fills the engraving in the orange head)
             * "NAFSAN" under the chassis   (orange, fills the engraving in the dark grey chassis)
             Each inlay file has the same coordinates as its part file: load both into the slicer as ONE
             object with two parts, then give each part its filament.

The existing files in STL/ and STL/single_parts/ are not touched.
Run: python colour_parts.py   (after bed_layouts.py)
"""
import os
import shutil

import bed_layouts as b
import dog_generator as g

OUT = os.path.join(b.OUT, "by_colour")
DIRS = {"ORANGE": os.path.join(OUT, "ORANGE"), "DARK_GREY": os.path.join(OUT, "DARK_GREY"),
        "inlays": os.path.join(OUT, "multicolour_inlays")}
COLOUR = {"cover": "ORANGE", "head": "ORANGE", "shin": "ORANGE", "tail": "ORANGE",
          "chassis": "DARK_GREY", "thigh": "DARK_GREY", "crank": "DARK_GREY"}
RGB = {"ORANGE": g.ORANGE, "DARK_GREY": g.DARK}
FILES = {"cover": "02_roof_cover_x1", "head": "03_head_x1_face_down", "shin": "05_shin_x4", "tail": "07_tail_x1",
         "chassis": "01_chassis_x1", "thigh": "04_thigh_x4", "crank": "06_tail_crank_x1"}


def inlays():
    """{part: (inlay mesh in the part's print position, inlay colour)} - the exact engraved volumes."""
    out = {}
    badge = g.roof_badge()
    if badge is not None:                                     # cover is printed roof-up, shifted by -WALL_H
        out["cover"] = (g.extrude(badge, g.TOP - g.ENGRAVE, g.TOP).translate((0, 0, -g.WALL_H)), "DARK_GREY")
    nose = g.hull2(g.circle(-3.2, 13.5, 2.2), g.circle(3.2, 13.5, 2.2), g.circle(0, 10.0, 1.8))
    mouth = g.hull2(g.circle(0, 9.0, 0.6), g.circle(0, 5.5, 0.6))
    face = g.extrude_x(nose + mouth, g.HEAD_XF - g.ENGRAVE, g.HEAD_XF)
    hd = g.head().rotate((0, 90, 0))                          # same move as bed_layouts.print_parts()
    out["head"] = (face.rotate((0, 90, 0)).translate((0, 0, -hd.bounding_box()[2])), "DARK_GREY")
    fb = g.floor_badge()
    if fb is not None:                                        # chassis is printed floor-down: first layers
        out["chassis"] = (g.extrude(fb, 0.0, g.ENGRAVE * 0.75), "ORANGE")
    return out


def bed_orange(P):
    """Cover + head on the bottom row; 4 shins (standing in a row) + tail above."""
    half = (b.BED - 2 * b.MARGIN) / 2
    shin = P["shin"].rotate((0, 0, 90))
    cw, cd, _ = b.size(P["cover"])
    hw, hdp, _ = b.size(P["head"])
    sw, sd, _ = b.size(shin)
    row1 = max(cd, hdp)
    y0 = -(row1 + b.GAP + sd) / 2
    parts = [("cover", b.place(P["cover"], -half, y0)),
             ("head", b.place(P["head"], -half + cw + b.GAP, y0))]
    y1 = y0 + row1 + b.GAP
    for i in range(4):
        parts.append((f"shin {i + 1}", b.place(shin, -half + i * (sw + b.GAP), y1)))
    parts.append(("tail", b.place(P["tail"], -half + 4 * (sw + b.GAP), y1)))
    return parts


def bed_dark(P):
    """Chassis + tail crank on the bottom row; 4 thighs (2 x 2) above."""
    half = (b.BED - 2 * b.MARGIN) / 2
    cw, cd, _ = b.size(P["chassis"])
    tw, td, _ = b.size(P["thigh"])
    y0 = -(cd + b.GAP + 2 * td + b.GAP) / 2
    parts = [("chassis", b.place(P["chassis"], -half, y0)),
             ("crank", b.place(P["crank"], -half + cw + b.GAP, y0))]
    for i in range(4):
        parts.append((f"thigh {i + 1}", b.place(P["thigh"], -half + (i % 2) * (tw + b.GAP),
                                                y0 + cd + b.GAP + (i // 2) * (td + b.GAP))))
    return parts


def main():
    for d in DIRS.values():
        os.makedirs(d, exist_ok=True)
    P = b.print_parts()
    INL = inlays()

    print("Single parts by colour:")
    for n, fn in FILES.items():
        col = COLOUR[n]
        g.save_stl(P[n], f"{col}_{fn}.stl", DIRS[col])
    print("Multi-colour inlays:")
    for n, (m, col) in INL.items():
        base = f"{COLOUR[n]}_{FILES[n]}.stl"
        g.save_stl(P[n], base, DIRS["inlays"])
        g.save_stl(m, f"{col}_{FILES[n]}_INLAY.stl", DIRS["inlays"])

    colours = {n: RGB[c] for n, c in COLOUR.items()}
    print("Print beds by colour:")
    for col, parts, stl in (
            ("ORANGE", bed_orange(P), "NAFSAN_DOG_BED_ORANGE_cover_head_4shins_tail.stl"),
            ("DARK_GREY", bed_dark(P), "NAFSAN_DOG_BED_DARK_GREY_chassis_4thighs_crank.stl")):
        parts = b.centre(parts)
        b.check(f"BED {col}", parts)
        g.save_stl(g.union([p for _, p in parts]), stl, DIRS[col])
        png = os.path.join(g.IMG_DIR, f"bed_{col.lower()}_layout.png")
        b.render_bed(parts, colours, png)
        shutil.copy2(png, os.path.join(DIRS[col], f"preview_bed_{col.lower()}.png"))

    # preview of the 2-colour details (cover, head, chassis underside) with their inlays in place
    items, x = [], -110.0
    for n in ("cover", "head", "chassis"):
        if n not in INL:
            continue
        m = P[n]
        if n == "chassis":                                     # show the underside
            m = m.rotate((180, 0, 0))
        bb = m.bounding_box()
        T = (x - bb[0], -(bb[1] + bb[4]) / 2, -bb[2])
        inl, col = INL[n]
        if n == "chassis":
            inl = inl.rotate((180, 0, 0))
        items += [(m.translate(T), RGB[COLOUR[n]]), (inl.translate(T), RGB[col])]
        x += bb[3] - bb[0] + 12
    png = os.path.join(g.IMG_DIR, "multicolour_inlays.png")
    g.render(items, png, az=-30, el=55, W=1400, Hh=800)
    shutil.copy2(png, os.path.join(DIRS["inlays"], "preview_inlays.png"))


if __name__ == "__main__":
    main()
