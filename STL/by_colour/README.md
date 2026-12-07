# NAFSAN DOG R1 – one plate per colour

Every part of one colour is on **one plate**: load one STL, load that filament, print. Three plates and three colours,
with no filament swaps. Every part is already in its print orientation, every plate fits a 200 × 200 mm printer,
and no supports are needed.

| Colour | Plate file | Parts | Layout | Filament |
|---|---|---|---|---|
| Blue | `BLUE/NAFSAN_DOG_PLATE_BLUE_chassis_4thighs_crank.stl` | chassis, 4 thighs, tail crank | 154 × 142 × 44 mm | ≈ 102 cm³ (≈ 127 g PLA) |
| Orange | `ORANGE/NAFSAN_DOG_PLATE_ORANGE_head_4shins_tail.stl` | head (face down), 4 shins, tail | 112 × 121 × 41 mm | ≈ 41 cm³ (≈ 51 g PLA) |
| Translucent | `TRANSLUCENT/NAFSAN_DOG_PLATE_TRANSLUCENT_cover.stl` | roof cover | 128 × 66 × 11 mm | ≈ 30 cm³ (≈ 38 g PLA) |

Filament weights are for solid parts, so a real print with infill uses less.

The translucent roof lets the LEDs of the Arduino and the HC-05 glow through. PETG or "natural" PLA gives the best glow.

![finished dog in the three colours](preview_finished_dog_colours.png)

| Blue | Orange | Translucent |
|---|---|---|
| ![blue](BLUE/preview_plate_blue.png) | ![orange](ORANGE/preview_plate_orange.png) | ![translucent](TRANSLUCENT/preview_plate_translucent.png) |

Each colour folder also has each part on its own (`…_x4` = print 4), for reprints.

## Multi-colour details (optional: AMS, MMU, IDEX or a manual filament change)

![inlays](multicolour_inlays/preview_inlays.png)

| Part | Inlay | Where it prints |
|---|---|---|
| `TRANSLUCENT_02_roof_cover_x1.stl` | `BLUE_02_roof_cover_x1_INLAY.stl`: "NAFSAN / DOG R1" | top 0.8 mm (last layers) |
| `ORANGE_03_head_x1_face_down.stl` | `BLUE_03_head_x1_face_down_INLAY.stl`: nose and mouth | first 0.8 mm (face is on the bed) |
| `BLUE_01_chassis_x1.stl` | `ORANGE_01_chassis_x1_INLAY.stl`: "NAFSAN" under the floor | first 0.6 mm |

Each inlay fills its part's engraving exactly and has the same coordinates as the part.
In the slicer, load the part and its inlay **together as one object with two parts**:

- Bambu Studio / OrcaSlicer / PrusaSlicer: select both files in one go and answer **Yes** to "load as a single object with multiple parts".
- Then give each part its filament.

No multi-material printer? Print the plates as they are. For blue lettering on the roof, you can instead pause at
3.2 mm (the last 0.8 mm of the roof) and swap to blue. The tail pivot boss above that height then prints blue too.

## Other colours

Edit `COLOUR` at the top of `CAD/colour_parts.py` (part → filament name), then run `python colour_parts.py`.
The plates are packed again automatically and checked to fit 200 × 200 mm.
