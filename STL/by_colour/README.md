# NAFSAN DOG R1: three colours on a 220 × 220 mm bed

`ALL_COLOURS_220mm/` has all 13 printed parts on one 220 × 220 mm layout, saved as **3 STL files, one per colour**:

| Print | Filament | File | Parts | Material |
|---|---|---|---|---|
| 1 | Blue | `NAFSAN_DOG_PLATE_220_BLUE_parts.stl` | chassis, 4 thighs, tail crank | ≈ 102 cm³ (≈ 127 g PLA, solid) |
| 2 | Orange | `NAFSAN_DOG_PLATE_220_ORANGE_parts.stl` | head (face down), 4 shins, tail | ≈ 41 cm³ (≈ 51 g PLA, solid) |
| 3 | Translucent | `NAFSAN_DOG_PLATE_220_TRANSLUCENT_parts.stl` | roof cover | ≈ 30 cm³ (≈ 38 g PLA, solid) |

The solid weights are upper limits: with infill the parts use less.

![all parts on one 220 mm plate](ALL_COLOURS_220mm/preview_plate_220_all_colours.png)

**Single-colour printer:** open one file, load that filament and print. Then do the next file.
Every part is already in its print orientation, and no supports are needed.

**Multi-colour printer:** load all 3 files at once as **one object with multiple parts**, then give each part its filament.
They share one layout, so the plate prints in one go.

- Bambu Studio / OrcaSlicer / PrusaSlicer: answer **Yes** to "load as a single object with multiple parts".
- Cura: select all 3 files and use **Merge** (Ctrl+Alt+G).

The tail crank's hole for the TT motor shaft (5.75 mm, 3.95 mm across the flats) allows for printed holes
shrinking, so it pushes on snugly. If it is still too tight, open it with a 5.5 mm drill turned by hand.

Made by `CAD/colour_parts.py`. To use other colours, edit `COLOUR` there and run it again.
