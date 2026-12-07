#!/usr/bin/env python3
"""NAFSAN DOG R1 - the printed parts sorted by filament colour: ONE PLATE PER COLOUR (no filament swaps).

  BLUE         chassis + 4 thighs + tail crank          -> STL/by_colour/BLUE/
  ORANGE       head + 4 shins + tail                    -> STL/by_colour/ORANGE/
  TRANSLUCENT  roof cover (the board LEDs glow through) -> STL/by_colour/TRANSLUCENT/
  inlays       optional 2-colour details for multi-material printers (AMS / MMU / IDEX)
               -> STL/by_colour/multicolour_inlays/
  ALL COLOURS  every part on ONE 220 x 220 mm plate for a multi-colour printer
               -> STL/by_colour/ALL_COLOURS_220mm/  (one STL per colour, same coordinates, + a 3MF)
               * roof text "NAFSAN / DOG R1"  (blue, fills the engraving in the translucent cover)
               * nose + mouth on the head     (blue, fills the engraving in the orange head)
               * "NAFSAN" under the chassis   (orange, fills the engraving in the blue chassis)
               Each inlay file has the same coordinates as its part file: load both into the slicer as ONE
               object with two parts, then give each part its filament.

Want other colours? Change COLOUR (part -> filament) below; every plate is packed automatically.
The files in STL/ and STL/single_parts/ are not touched.
Run: python colour_parts.py
"""
import os
import random
import shutil
import zipfile

import numpy as np

import bed_layouts as b
import dog_generator as g

OUT = os.path.join(b.OUT, "by_colour")
COLOUR = {"chassis": "BLUE", "thigh": "BLUE", "crank": "BLUE",
          "head": "ORANGE", "shin": "ORANGE", "tail": "ORANGE",
          "cover": "TRANSLUCENT"}
INLAY_COLOUR = {"cover": "BLUE", "head": "BLUE", "chassis": "ORANGE"}
RGB = {"BLUE": (28, 82, 178), "ORANGE": g.ORANGE, "TRANSLUCENT": (218, 228, 234)}   # translucent drawn frosted
COUNT = {"thigh": 4, "shin": 4}
FILES = {"chassis": "01_chassis_x1", "cover": "02_roof_cover_x1", "head": "03_head_x1_face_down",
         "thigh": "04_thigh_x4", "shin": "05_shin_x4", "crank": "06_tail_crank_x1", "tail": "07_tail_x1"}
COLOURS = list(dict.fromkeys(COLOUR.values()))
DIRS = {c: os.path.join(OUT, c) for c in COLOURS}
DIRS["inlays"] = os.path.join(OUT, "multicolour_inlays")
DIRS["all"] = os.path.join(OUT, "ALL_COLOURS_220mm")
BIG = 220.0                                   # bed for the all-colours plate


def inlays():
    """{part: inlay mesh in the part's print position} - the exact engraved volumes."""
    out = {}
    badge = g.roof_badge()
    if badge is not None:                                     # cover is printed roof-up, shifted by -WALL_H
        out["cover"] = g.extrude(badge, g.TOP - g.ENGRAVE, g.TOP).translate((0, 0, -g.WALL_H))
    nose = g.hull2(g.circle(-3.2, 13.5, 2.2), g.circle(3.2, 13.5, 2.2), g.circle(0, 10.0, 1.8))
    mouth = g.hull2(g.circle(0, 9.0, 0.6), g.circle(0, 5.5, 0.6))
    face = g.extrude_x(nose + mouth, g.HEAD_XF - g.ENGRAVE, g.HEAD_XF)
    hd = g.head().rotate((0, 90, 0))                          # same move as bed_layouts.print_parts()
    out["head"] = face.rotate((0, 90, 0)).translate((0, 0, -hd.bounding_box()[2]))
    fb = g.floor_badge()
    if fb is not None:                                        # chassis is printed floor-down: first layers
        out["chassis"] = g.extrude(fb, 0.0, g.ENGRAVE * 0.75)
    return out


def shelf(pieces):
    """Rows left to right, deepest first. pieces: [(name, mesh)]. Returns placed pieces or None if too big."""
    lim = b.BED - 2 * b.MARGIN
    pieces = sorted(pieces, key=lambda p: -b.size(p[1])[1])
    out, x, y, row_d = [], 0.0, 0.0, 0.0
    for n, m in pieces:
        w, d, _ = b.size(m)
        if x > 0 and x + w > lim:
            x, y, row_d = 0.0, y + row_d + b.GAP, 0.0
        if x + w > lim or y + d > lim:
            return None
        out.append((n, b.place(m, x, y)))
        x, row_d = x + w + b.GAP, max(row_d, d)
    return out


def plate(P, colour):
    """All parts of one colour on one 200 x 200 plate: tries each part turned 0 / 90 deg, keeps the tightest."""
    names = [n for n in FILES if COLOUR[n] == colour]
    best = None
    for mask in range(2 ** len(names)):
        pieces = []
        for i, n in enumerate(names):
            m = P[n].rotate((0, 0, 90)) if mask >> i & 1 else P[n]
            for k in range(COUNT.get(n, 1)):
                pieces.append((f"{n} {k + 1}" if COUNT.get(n, 1) > 1 else n, m))
        laid = shelf(pieces)
        if laid is None:
            continue
        bb = g.union([m for _, m in laid]).bounding_box()
        score = max(bb[3] - bb[0], bb[4] - bb[1]) + 0.01 * (bb[3] - bb[0]) * (bb[4] - bb[1])
        if best is None or score < best[0]:
            best = (score, laid)
    assert best is not None, f"{colour}: does not fit one {b.BED:.0f} mm plate"
    return b.centre(best[1])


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


def write_3mf(path, groups, offset):
    """groups: [(object name, Manifold, rgb)] -> 3MF, one object per colour (named, with its display colour),
    placed on a bed whose corner is (0, 0): slicers keep the layout."""
    mats = "".join(f'<base name="{n}" displaycolor="#{c[0]:02X}{c[1]:02X}{c[2]:02X}FF"/>' for n, _, c in groups)
    objs, items = [], []
    for i, (name, m, _) in enumerate(groups):
        mesh = m.translate(offset).to_mesh()
        v = np.asarray(mesh.vert_properties)[:, :3]
        t = np.asarray(mesh.tri_verts)
        vs = "".join(f'<vertex x="{x:.4f}" y="{y:.4f}" z="{z:.4f}"/>' for x, y, z in v)
        ts = "".join(f'<triangle v1="{a}" v2="{b_}" v3="{c}"/>' for a, b_, c in t)
        oid = i + 2
        objs.append(f'<object id="{oid}" name="{name}" type="model" pid="1" pindex="{i}">'
                    f'<mesh><vertices>{vs}</vertices><triangles>{ts}</triangles></mesh></object>')
        items.append(f'<item objectid="{oid}"/>')
    model = ('<?xml version="1.0" encoding="UTF-8"?>\n'
             '<model unit="millimeter" xml:lang="en-US" '
             'xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">'
             '<metadata name="Title">NAFSAN DOG R1 - all parts, one 220 mm plate</metadata>'
             f'<resources><basematerials id="1">{mats}</basematerials>{"".join(objs)}</resources>'
             f'<build>{"".join(items)}</build></model>')
    ct = ('<?xml version="1.0" encoding="UTF-8"?>\n<Types xmlns="http://schemas.openxmlformats.org/package/2006/'
          'content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.'
          'relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing'
          '-3dmodel+xml"/></Types>')
    rels = ('<?xml version="1.0" encoding="UTF-8"?>\n<Relationships xmlns="http://schemas.openxmlformats.org/'
            'package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.'
            'microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("[Content_Types].xml", ct)
        z.writestr("_rels/.rels", rels)
        z.writestr("3D/3dmodel.model", model)
    print(f"  {os.path.basename(path):44s} {len(groups)} objects  {os.path.getsize(path) / 1e6:.1f} MB")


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


def render_plate(parts, colours, path):
    """Like bed_layouts.render_bed, on a dark textured-PEI plate so every filament colour shows."""
    plate = g.box(-b.BED / 2, b.BED / 2, -b.BED / 2, b.BED / 2, -1.2, -0.2)
    g.render([(plate, (62, 64, 70))] + [(p, colours[n.split()[0]]) for n, p in parts], path,
             az=-35, el=50, W=1200, Hh=900)


def main():
    for root, _, files in os.walk(OUT):                       # start clean (old colour sets)
        for f in files:
            if f.endswith((".stl", ".png")):
                os.remove(os.path.join(root, f))
        if root != OUT and not os.listdir(root):
            try:
                os.rmdir(root)
            except OSError:
                pass                                          # (a sync tool may hold an empty folder)
    for d in DIRS.values():
        os.makedirs(d, exist_ok=True)
    P = b.print_parts()
    INL = inlays()

    print("Single parts by colour:")
    for n, fn in FILES.items():
        g.save_stl(P[n], f"{COLOUR[n]}_{fn}.stl", DIRS[COLOUR[n]])
    print("Multi-colour inlays:")
    for n, m in INL.items():
        g.save_stl(P[n], f"{COLOUR[n]}_{FILES[n]}.stl", DIRS["inlays"])
        g.save_stl(m, f"{INLAY_COLOUR[n]}_{FILES[n]}_INLAY.stl", DIRS["inlays"])

    colours = {n: RGB[c] for n, c in COLOUR.items()}
    print("One plate per colour:")
    for col in COLOURS:
        parts = plate(P, col)
        b.check(f"PLATE {col}", parts)
        what = "_".join(f"{COUNT[n]}{n}s" if n in COUNT else n for n in FILES if COLOUR[n] == col)
        g.save_stl(g.union([m for _, m in parts]), f"NAFSAN_DOG_PLATE_{col}_{what}.stl", DIRS[col])
        png = os.path.join(g.IMG_DIR, f"plate_{col.lower()}.png")
        render_plate(parts, colours, png)
        shutil.copy2(png, os.path.join(DIRS[col], f"preview_plate_{col.lower()}.png"))

    # 2-colour details (cover, head, chassis underside) with their inlays in place
    items, x = [], -110.0
    for n in ("cover", "head", "chassis"):
        if n not in INL:
            continue
        m, inl = P[n], INL[n]
        if n == "chassis":                                     # show the underside
            m, inl = m.rotate((180, 0, 0)), inl.rotate((180, 0, 0))
        bb = m.bounding_box()
        T = (x - bb[0], -(bb[1] + bb[4]) / 2, -bb[2])
        items += [(m.translate(T), RGB[COLOUR[n]]), (inl.translate(T), RGB[INLAY_COLOUR[n]])]
        x += bb[3] - bb[0] + 12
    png = os.path.join(g.IMG_DIR, "multicolour_inlays.png")
    g.render(items, png, az=-30, el=55, W=1400, Hh=800)
    shutil.copy2(png, os.path.join(DIRS["inlays"], "preview_inlays.png"))

    # every part, all colours, on one 220 x 220 plate (multi-colour printer)
    print(f"All colours on one {BIG:.0f} mm plate:")
    parts = plate_all(P)
    w, d, _ = b.check(f"PLATE ALL {BIG:.0f}", parts, bed=BIG)
    groups = []
    for col in COLOURS:
        mine = [m for k, m in parts if COLOUR[k.split()[0]] == col]
        m = g.union(mine)
        g.save_stl(m, f"NAFSAN_DOG_PLATE_220_{col}_parts.stl", DIRS["all"])
        groups.append((f"NAFSAN DOG {col}", m, RGB[col]))
    write_3mf(os.path.join(DIRS["all"], "NAFSAN_DOG_PLATE_220_3_colours.3mf"), groups, (BIG / 2, BIG / 2, 0))
    png = os.path.join(g.IMG_DIR, "plate_220_all_colours.png")
    bed_m = g.box(-BIG / 2, BIG / 2, -BIG / 2, BIG / 2, -1.2, -0.2)
    g.render([(bed_m, (62, 64, 70))] + [(m, colours[k.split()[0]]) for k, m in parts], png,
             az=-35, el=50, W=1200, Hh=900)
    shutil.copy2(png, os.path.join(DIRS["all"], "preview_plate_220_all_colours.png"))

    png = os.path.join(g.IMG_DIR, "dog_colours.png")
    dog_in_colours(png)
    shutil.copy2(png, os.path.join(OUT, "preview_finished_dog_colours.png"))


if __name__ == "__main__":
    main()
