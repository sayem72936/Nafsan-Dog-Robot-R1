# NAFSAN DOG R1 – print files by colour

The same parts as in `STL/`, sorted by filament colour. Print **one bed per colour**, with no filament swaps.
Every part is already in its print orientation, and both beds fit a 200 × 200 mm printer. No supports are needed.

| Folder | Colour | Parts | Bed layout |
|---|---|---|---|
| `ORANGE/` | orange | roof cover, head (face down), 4 shins, tail | 182 × 144 × 41 mm |
| `DARK_GREY/` | dark grey | chassis, 4 thighs, tail crank | 154 × 128 × 44 mm |
| `multicolour_inlays/` | both | optional 2-colour details for multi-material printers | – |

Each colour folder holds a `NAFSAN_DOG_BED_….stl` (the whole bed) and each part on its own (`…_x4` = print 4).

| Orange bed | Dark grey bed |
|---|---|
| ![orange](ORANGE/preview_bed_orange.png) | ![dark grey](DARK_GREY/preview_bed_dark_grey.png) |

You can use any two colours you like. The file names only say which parts go together.

## Multi-colour details (optional: AMS, MMU, IDEX or a manual filament change)

![inlays](multicolour_inlays/preview_inlays.png)

| Part | Inlay | Where it prints |
|---|---|---|
| `ORANGE_02_roof_cover_x1.stl` | `DARK_GREY_02_roof_cover_x1_INLAY.stl`: "NAFSAN / DOG R1" | top 0.8 mm (last layers) |
| `ORANGE_03_head_x1_face_down.stl` | `DARK_GREY_03_head_x1_face_down_INLAY.stl`: nose and mouth | first 0.8 mm (face is on the bed) |
| `DARK_GREY_01_chassis_x1.stl` | `ORANGE_01_chassis_x1_INLAY.stl`: "NAFSAN" under the floor | first 0.6 mm |

Each inlay fills its part's engraving exactly and has the same coordinates as the part.
In the slicer, load the part and its inlay **together as one object with two parts**:

- Bambu Studio / OrcaSlicer / PrusaSlicer: select both files in one go and answer **Yes** to "load as a single object with multiple parts".
- Then give each part its filament.

No multi-material printer? Print the single-colour files and fill the engraving with paint. For the roof, you can instead
pause at 3.2 mm (the last 0.8 mm of the roof) and swap filament. The tail pivot boss above that height then prints in the second colour too.

Made by `CAD/colour_parts.py`.
