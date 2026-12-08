#!/usr/bin/env python3
"""NAFSAN DOG R1 - all printed parts on ONE 220 x 220 mm layout, saved as 3 STL files, one per filament colour.

  STL/by_colour/ALL_COLOURS_220mm/
    NAFSAN_DOG_PLATE_220_BLUE_parts.stl         chassis + 4 thighs + tail crank
    NAFSAN_DOG_PLATE_220_ORANGE_parts.stl       head + 4 shins + tail
    NAFSAN_DOG_PLATE_220_TRANSLUCENT_parts.stl  roof cover (the board LEDs glow through)

Single-colour printer: print the 3 files one after the other (one filament each).
Multi-colour printer: load the 3 files together as one object with 3 parts (they share one layout).

Want other colours? Change COLOUR (part -> filament) below; the plate is packed again automatically.
The files in STL/ and STL/single_parts/ are not touched.
Run: python colour_parts.py   (after bed_layouts.py)
"""
import os
import random
import shutil

import bed_layouts as b
import dog_generator as g

OUT = os.path.join(b.OUT, "by_colour")
ALL = os.path.join(OUT, "ALL_COLOURS_220mm")
COLOUR = {"chassis": "BLUE", "thigh": "BLUE", "crank": "BLUE",
          "head": "ORANGE", "shin": "ORANGE", "tail": "ORANGE",
          "cover": "TRANSLUCENT"}
RGB = {"BLUE": (28, 82, 178), "ORANGE": g.ORANGE, "TRANSLUCENT": (218, 228, 234)}   # translucent drawn frosted
COUNT = {"thigh": 4, "shin": 4}
FILES = ("chassis", "cover", "head", "thigh", "shin", "crank", "tail")
COLOURS = list(dict.fromkeys(COLOUR.values()))
BIG = 220.0                                   # printer bed


def maxrects(rects, W, H, gap):
    """Pack rectangles [(key, w, d)] into W x H (gap between them), each may turn 90 deg.
    Max-rects, best-short-side-fit. Returns {key: (x, y, turned)} or None."""
    free, out = [(0.0, 0.0, W + gap, H + gap)], {}
    for key, w, d in rects:
        best = None
        for rot in (0, 1):
            ww, dd = ((d, w) if rot else (w, d))
            ww, dd = ww + gap, dd + gap
            for fx, fy, fw, fh in free:
                if ww <= fw + 1e-9 and dd <= fh + 1e-9:
                    score = (min(fw - ww, fh - dd), fy, fx)
                    if best is None or score < best[0]:
                        best = (score, fx, fy, ww, dd, rot)
        if best is None:
            return None
        _, x, y, ww, dd, rot = best
        out[key] = (x, y, rot)
        nf = []
        for fx, fy, fw, fh in free:
            if x >= fx + fw or x + ww <= fx or y >= fy + fh or y + dd <= fy:
                nf.append((fx, fy, fw, fh))
                continue
            if x > fx:
                nf.append((fx, fy, x - fx, fh))
            if x + ww < fx + fw:
                nf.append((x + ww, fy, fx + fw - x - ww, fh))
            if y > fy:
                nf.append((fx, fy, fw, y - fy))
            if y + dd < fy + fh:
                nf.append((fx, y + dd, fw, fy + fh - y - dd))
        free = [r for r in nf if not any(o is not r and o[0] <= r[0] and o[1] <= r[1] and
                                         o[0] + o[2] >= r[0] + r[2] and o[1] + o[3] >= r[1] + r[3] for o in nf)]
    return out


def plate_all(P, bed=BIG, tries=20000):
    """Every printed part (all colours) on one bed x bed plate. Deterministic search over packing orders;
    keeps the layout with the smallest footprint."""
    lim = bed - 2 * b.MARGIN
    pieces = []
    for n in FILES:
        for k in range(COUNT.get(n, 1)):
            pieces.append((f"{n} {k + 1}" if COUNT.get(n, 1) > 1 else n, n))
    rnd = random.Random(7)
    best = None
    order = sorted(pieces, key=lambda p: -b.size(P[p[1]])[0] * b.size(P[p[1]])[1])
    for t in range(tries):
        if t:
            order = rnd.sample(pieces, len(pieces))
        r = maxrects([(k, *b.size(P[n])[:2]) for k, n in order], lim, lim, b.GAP)
        if r is None:
            continue
        laid = []
        for k, n in pieces:
            x, y, rot = r[k]
            m = P[n].rotate((0, 0, 90)) if rot else P[n]
            laid.append((k, b.place(m, x, y)))
        bb = g.union([m for _, m in laid]).bounding_box()
        score = (bb[3] - bb[0]) * (bb[4] - bb[1])
        if best is None or score < best[0] - 1:
            best = (score, laid)
        if t > 300 and best is not None:
            break
    assert best is not None, f"the parts do not fit one {bed:.0f} mm plate"
    return b.centre(best[1])


def dog_in_colours(path):
    """Finished robot with the printed parts in the plate colours (translucent drawn frosted)."""
    saved = dict(g.PART_COL)
    g.PART_COL.update({n: RGB[c] for n, c in COLOUR.items()})  # printed parts only, looked up by name
    try:
        items = g.assembly_items()
    finally:
        g.PART_COL.clear()
        g.PART_COL.update(saved)
    items[0] = (items[0][0], RGB[COLOUR["chassis"]])            # assembly_items order: chassis, cover, ...
    items[1] = (items[1][0], RGB[COLOUR["cover"]])
    g.render(g.ground(items), path, az=-35, el=24)


def main():
    for root, _, files in os.walk(OUT):                       # start clean: only this plate stays
        for f in files:
            if f.endswith((".stl", ".png", ".3mf")):
                os.remove(os.path.join(root, f))
    os.makedirs(ALL, exist_ok=True)
    P = b.print_parts()
    print(f"All parts on one {BIG:.0f} mm layout, one STL per colour:")
    parts = plate_all(P)
    b.check(f"PLATE {BIG:.0f}", parts, bed=BIG)
    for col in COLOURS:
        m = g.union([m for k, m in parts if COLOUR[k.split()[0]] == col])
        g.save_stl(m, f"NAFSAN_DOG_PLATE_220_{col}_parts.stl", ALL)
    colours = {n: RGB[c] for n, c in COLOUR.items()}
    png = os.path.join(g.IMG_DIR, "plate_220_all_colours.png")
    bed_m = g.box(-BIG / 2, BIG / 2, -BIG / 2, BIG / 2, -1.2, -0.2)
    g.render([(bed_m, (62, 64, 70))] + [(m, colours[k.split()[0]]) for k, m in parts], png,
             az=-35, el=50, W=1200, Hh=900)
    shutil.copy2(png, os.path.join(ALL, "preview_plate_220_all_colours.png"))
    dog_in_colours(os.path.join(g.IMG_DIR, "dog_colours.png"))


if __name__ == "__main__":
    main()
