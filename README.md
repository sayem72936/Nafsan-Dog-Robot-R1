# NAFSAN DOG R1 – 3D-printed Arduino robot dog

![NAFSAN DOG R1](Images/dog_iso.png)

A four-legged robot dog that walks, trots, turns, sits, lies down, gives its paw, does a play bow,
dances, wags its tail, barks, looks around and avoids obstacles on its own. It can also follow your
hand. It runs on an **Arduino Nano on a Nano expansion board**, moves on **9 hobby servos** (2 per
leg + 1 for the neck), wags a tail with a **yellow TT gear motor**, sees with an **HC-SR04** (the
eyes in its head) and is driven from an **Android phone over Bluetooth**.

Everything is made from basic hobby parts: SG90 / MG90S servos, a TT motor with a DRV8833 driver, an HC-05 (or HM-10), an HC-SR04,
2 × 18650 cells and a 5 V buck converter.

![The dog trotting with its tail wagging (from the animation)](Images/dog_animation_preview.gif)

**▶ Watch the 3D animation:** [Images/dog_animation.mp4](Images/dog_animation.mp4) (72 s). It starts with the
electronics kit, puts the dog together, then shows the trot with a wagging tail, turning, the walk gait, sit,
give paw, play bow, dance, push-ups, look around, lie down, auto avoid and follow me. The legs, head and tail
are driven by a copy of the Arduino sketch, so it moves exactly as the real dog does.

| Folder | What's inside |
|---|---|
| `STL/` | **The print files: 2 beds for a 200 × 200 mm printer**, already laid out in print orientation, plus previews. `STL/single_parts/` has each part alone, for reprints or smaller printers. `STL/by_colour/ALL_COLOURS_220mm/` = all parts on one 220 × 220 mm layout as 3 STLs, one per colour (blue, orange, translucent). |
| `CAD/` | Parametric source (Python). `dog_generator.py` = the parts, `check_fit.py` = fit and collision tests, `bed_layouts.py` = print beds, `colour_parts.py` = print files by colour, `kit_models.py` = true-colour models of the electronics, `animate.py` = the 3D animation. `check_fit_report.txt` = the latest test result. |
| `Arduino/NafsanDogR1/` | Arduino Nano sketch. It compiles cleanly: 16.1 KB flash (52 %), 533 B RAM. |
| `PhoneApp/NafsanDog_Controller.aia` | Android controller app (MIT App Inventor project). `build_aia.py` regenerates it. |
| `Images/` | Rendered views, the electronics kit (`dog_electronics_kit.png`), bed previews, the 2D design sheet (`dog_2D_design_sheet.png` / `.svg`), the wiring diagram (`dog_wiring_diagram.png` / `.svg`), the step-by-step assembly pictures (`guide/`) and the 3D animation (`dog_animation.mp4`). |
| `Nafsan Dog Robot R1 - Build Guide.pdf` | **This guide as a printable PDF**, with all the pictures. `CAD/build_guide_pdf.py` rebuilds it after you edit this README. |

---

## 1. How it works

Each leg has two servos, like a real dog's shoulder and elbow:

- **Hip servo** (in the side wall of the chassis, shaft pointing out): swings the thigh forward and back.
- **Knee servo** (in the printed thigh): bends the shin. The knees point backwards, like a dog's.

A **neck servo** in the roof turns the head left and right, so the HC-SR04 eyes can look around.
A **TT gear motor** under the roof turns a small crank. Its pin runs in a slot in the tail lever,
so the tail wags ±19° while the motor spins one way. A small **DRV8833** motor driver module, run from A0, switches the motor.

Walking uses a **trot** (diagonal legs step together, faster) or a **walk** (one leg at a time,
slower but steadier). You switch between them in the app. All 4 thighs are identical and all 4
shins are identical, so you print 4 of each.

### Honeycomb body and brick-compatible studs

- **Honeycomb:** the side walls and the roof have honeycomb holes, the same pattern as NAFSAN Robot 1 (5.2 mm hexagons, 2.4 mm webs).
  You can see the electronics inside. The parts stay light, and they still print without supports.
- **Studs that fit LEGO® bricks: 2 × 4 on top, 2 × 4 underneath.** 8 studs (2 × 4) on the roof, between the two text lines, plus 2 on the front and 2 on the back, all standard 4.8 mm studs on the standard 8 mm brick grid.
  Under the body, in front of the battery and beside the buck converter, are 8 matching **sockets** (2 × 4) that take the studs of a 2 × 4 brick or plate from below.
  (Studs pointing down can't print, because the floor lies on the print bed.)
  Eight points hold far better than two, so you can build bigger things on the dog: a rider, a sensor holder, a cargo box, a trailer hitch, a nameplate.
  `check_fit.py` checks that a 2 × 4 brick on the roof or in the sockets, and a 1 × 2 brick on the front or back, stays clear of the legs, head and tail through their whole range.

| Walking | Sitting |
|---|---|
| ![walking](Images/dog_walking.png) | ![sitting](Images/dog_sitting.png) |

| Side | Inside (roof removed) |
|---|---|
| ![side](Images/dog_side.png) | ![inside](Images/dog_inside.png) |

Main sizes: chassis 128 × 66 × 44 mm + 4 mm roof. The whole dog is about 168 × 146 × 162 mm
(L × W × H, head and tail included). The hip axes are 100 mm apart and 80 mm above the ground,
with 33 mm clearance under the battery. Thigh 45 mm, shin 50 mm.

### 2D design sheet

All views to scale with the main dimensions, and every part numbered (`Images/dog_2D_design_sheet.png`, or the `.svg` to zoom or print sharp):

![2D design sheet](Images/dog_2D_design_sheet.png)

## 2. Parts list

All the electronics, drawn to scale with the colours and markings of the real parts:

![The electronics kit](Images/dog_electronics_kit.png)

| Qty | Part | Notes |
|---|---|---|
| 1 | Arduino Nano (ATmega328P) | Clone is fine |
| 1 | Nano expansion board / Nano I/O shield with 3-pin S-V-G servo headers | **Must be 42–56 mm wide and at most 69 mm long.** Tested sizes: 60 × 56, 69 × 54 and 53 × 42 mm. Narrower boards put their plugs under the TT motor. |
| 8 | **MG90S** metal-gear micro servo (recommended) or SG90, each with its single-arm horn and screws | The legs carry the whole dog. **MG90S is strongly recommended** for all 8 leg servos; SG90 plastic gears strip and sag. |
| 1 | SG90 micro servo | Neck (light load, SG90 is fine) |
| 1 | TT gear motor (yellow, 3–6 V, 1:48), straight or single-shaft | The tail |
| 1 | **DRV8833** dual motor driver module (small red 2 × 6-pin board) | Drives the tail motor (only channel 1 is used) |
| 1 + 1 | 1 kΩ + 2 kΩ resistors | HC-05 RX divider (**needed**) |
| 1 | Bluetooth module: **HC-05 / HC-06** (Android only) **or HM-10** (iPhone and Android) | |
| 1 | HC-SR04 ultrasonic sensor | The eyes |
| 1 | 2 × 18650 battery holder + 2 × 18650 cells | 7.4 V |
| 1 | 5 V buck converter, **3 A or more** (MP1584EN 3 A mini, a 5 V 3 A RC UBEC, or an XL4015) | Powers the servos. The Nano board's own regulator is far too weak for 9 servos. |
| 1 | KCD1 mini rocker switch (cut-out 19 × 13 mm) | In the roof |
| 1 | 470–1000 µF / 10 V capacitor | Across the 5 V rail, stops resets |
| 2 | 10 kΩ resistor | Battery voltage sensing (optional) |
| 1 | Passive buzzer | Optional: barks and beeps |
| 4 | M3 × 10 screws | Roof to the 4 corner posts (they cut their own thread) |
| 1 | M3 × 10 screw | Tail pivot |
| 2 + 2 | M3 × 25 screws + M3 nuts | TT motor under the roof |
| 18 + 9 | M2 self-tapping ear screws + horn screws | Included with the servos |
| 2 | Velcro straps, 16 mm wide, ~20 cm | Battery holder |
| 1 | Small zip tie | Holds the HC-SR04 in the head |
| — | Double-sided foam tape, Dupont jumper wires (F-F, about 20 cm for the head), thin hook-up wire, heat-shrink | |
| 4 | Optional: rubber feet (heat-shrink tube or silicone tips) | Better grip on smooth floors |

## 3. Printing

Two jobs. Both files are in `STL/`, laid out for a **200 × 200 mm bed** (each layout fits inside 190 × 190 mm), every part in its print orientation:

| File | On the bed | Layout | Supports |
|---|---|---|---|
| `NAFSAN_DOG_BED_1_chassis_cover_4shins.stl` | Chassis (open side up) + roof cover + 4 shins | 178 × 140 × 44 mm | none |
| `NAFSAN_DOG_BED_2_head_4thighs_tail_crank.stl` | Head (face down) + 4 thighs + tail + tail crank | 121 × 142 × 41 mm | none |

| Bed 1 | Bed 2 |
|---|---|
| ![bed 1](Images/bed_1_layout.png) | ![bed 2](Images/bed_2_layout.png) |

**Settings:** PLA or PETG, 0.2 mm layers, 3 walls, 25 % infill (use 40 % for the thighs and shins if
your slicer allows per-object settings). No supports, no brim needed.

- The horn pockets are on the bed side of the thighs and shins. Turn on elephant-foot compensation
  (or use a light first-layer squish) so the pockets keep their size.
- The head prints face down: the eye holes and the engraved nose are on the first layer.
- The "NAFSAN / DOG R1" lettering is engraved 0.8 mm into the roof. Fill it with white paint or a paint marker.
- The honeycomb holes in the side walls have flat tops (3 mm bridges), so they print without supports. The front and back
  The studs print lying sideways. They come out fine, but if yours are rough on top, a quick sand gives a smoother click.
- Studs too tight or too loose on LEGO® bricks? Change `STUD_D` (default 4.85 mm) in `CAD/lego.py` by ±0.05 mm. Sockets: `SOCKET_D` (default 5.0 mm) by ±0.1 mm.
- Smaller printer? Use `STL/single_parts/` (the biggest part, the chassis, is 128 × 66 mm).

### Printing in three colours (blue, orange, translucent) on a 220 × 220 mm bed

`STL/by_colour/ALL_COLOURS_220mm/` has all 13 parts on one 220 × 220 mm layout, saved as **3 STL files, one per colour**:

| Print | Filament | File | Parts |
|---|---|---|---|
| 1 | Blue | `NAFSAN_DOG_PLATE_220_BLUE_parts.stl` | chassis + 4 thighs + tail crank |
| 2 | Orange | `NAFSAN_DOG_PLATE_220_ORANGE_parts.stl` | head + 4 shins + tail |
| 3 | Translucent | `NAFSAN_DOG_PLATE_220_TRANSLUCENT_parts.stl` | roof cover (the board LEDs glow through) |

- **Single-colour printer:** print the 3 files one after the other, changing filament in between.
- **Multi-colour printer:** load all 3 together as one object with 3 parts. They share one layout, so you get one print.

![all parts on one 220 mm plate](Images/plate_220_all_colours.png)

![the dog in blue, orange and translucent](Images/dog_colours.png)

To use other colours, edit `COLOUR` in `CAD/colour_parts.py` and run it again.

## 4. Measure first (2 minutes with calipers)

Servos and horns differ slightly between makers. The defaults are typical SG90 / MG90S sizes. If
yours differ, change the number at the top of `CAD/dog_generator.py`, then run the scripts again (section 10).

| Parameter | Default | What it is |
|---|---|---|
| `SV_L`, `SV_W` | 22.8, 12.2 | Servo case length and width |
| `FL_Z` | 15.9 | Case bottom to the underside of the mounting ears |
| `FL_HOLE` | 27.8 | Distance between the 2 ear screw holes |
| `HORN_ARM` | 15.0 | Horn centre to the centre of the rounded arm tip |
| `HORN_ROOT_W`, `HORN_TIP_W`, `HORN_T` | 5.8, 4.0, 1.6 | Horn arm width at the hub, at the tip, and thickness |
| `HORN_FIT`, `SV_FIT` | 0.2, 0.3 | Clearances. Raise them if the horn or the servo is too tight. |
| `TT_HOLE_DX`, `TT_HOLE_DY` | 20.0, 8.75 | TT motor: shaft to the 2 mounting holes |
| `BOARD` | 60, 56 | Your expansion board (only used by the fit test) |

Quick test: print one thigh first (7 g). Press a horn into its pocket and push a servo into its
window. If both fit, print everything.

## 5. Wiring

![Wiring diagram](Images/dog_wiring_diagram.png)

For a sharp version you can zoom or print, open `Images/dog_wiring_diagram.svg` (regenerated by
`CAD/dog_wiring.py`). The HC-SR04, buzzer, tail driver and HC-05 take their 5 V and GND from the
V / G pins of the headers they plug into, so almost every connection is a plug on the expansion board.

**Power**

```
 BATTERY + ──► roof SWITCH ──► BUCK IN+        BUCK OUT+ (5.0–5.2 V) ──► D13 header "V" (servo rail)
 BATTERY – ─────────────────► BUCK IN–        BUCK OUT– ─────────────► D13 header "G"
                                              + 470–1000 µF capacitor across V and G
```

- **Set the buck to 5.0–5.2 V with a multimeter BEFORE you connect it.**
- Feed the 5 V into the free D13 header's **V** and **G** pins (or into the board's servo-power
  terminal if it has one). That powers all 9 servos, the tail motor and the Nano. Do not use the
  board's DC jack at the same time.
- If your board has a jumper that selects where the servo V rail gets power, set it to the external / 5 V input.
- The battery and buck sit under the floor. Their wires come up through the hole in the floor, at the front.

**Signals**

| From | To | Note |
|---|---|---|
| Front-left **hip** servo | D2 | Servo plugs: brown = G, red = V, orange = S |
| Front-left **knee** servo | D3 | |
| Front-right hip / knee | D4 / D5 | |
| Rear-left hip / knee | D6 / D7 | |
| Rear-right hip / knee | D8 / D9 | |
| **Neck** servo | D10 | |
| HC-SR04 VCC / TRIG | D11 V / D11 S | 4 jumper wires up the neck, leave a loose loop |
| HC-SR04 ECHO / GND | D12 S / D12 G | |
| HC-05 VCC / GND | D0 V / D0 G | |
| HC-05 **TXD** | **D0 S (RX)** | |
| HC-05 **RXD** | **D1 S (TX) through a divider** | D1 S → 1 kΩ → RXD, and RXD → 2 kΩ → D1 G (5 V → 3.3 V) |
| DRV8833 **IN1** / **VCC** / **GND** | A0 S / A0 V / A0 G | 3 jumper wires from the A0 header (5 V powers the module and the motor) |
| DRV8833 **IN2** | A2 S | The sketch keeps it LOW, so the motor turns one way |
| Tail TT motor | DRV8833 **OUT1** / **OUT2** | Either way round: the tail wags whichever way the motor turns |
| Buzzer + / – | A1 S / A1 G | Optional |
| Battery + (after the switch) | 10 kΩ → **A6** → 10 kΩ → GND | Optional: battery voltage in the app |

**HM-10 instead of the HC-05 (for iPhones):** connect it exactly the same way: the same four wires on the same pins, with the same divider on RXD, at the same 9600 baud. The Arduino code doesn't change. Choose an HM-10 (or a BT05 / JDY-08 clone) on a breakout board marked VCC 3.6–6 V, so it can run from 5 V.


**Tail motor driver (DRV8833).** Never wire the TT motor straight to an Arduino pin: it draws far
more current than a pin can give. The DRV8833 module does the switching and has its own protection,
so no transistor, resistor or diode is needed:

```
 A0 S ──► IN1        A0 V (5 V) ──► VCC        OUT1 ──► TT motor
 A2 S ──► IN2        A0 G ──────► GND         OUT2 ──► TT motor
 EEP and ULT stay free
```

Most DRV8833 boards switch themselves on. If the motor never turns, link **EEP to VCC** with a short
jumper (some boards have no pull-up on EEP).

Label each servo cable (FL-H, FL-K, … NECK) before you build the legs. It saves a lot of guessing.

## 6. Assembly

**Tools:** small Phillips screwdriver, 2.5 mm Allen key, soldering iron, side cutters, multimeter,
and **a box or a stack of books about 8 cm high** to lift the dog while you fit the legs.

### Which part goes where

| Part | Where it goes | Fixed with |
|---|---|---|
| Chassis (printed, dark) | The body. Hip servos in the side walls, board on the floor pads, battery and buck underneath. | — |
| 4 × hip servo (MG90S) | In the 4 side-wall windows, pushed in from outside, shaft outward near the top | 2 ear screws each |
| 2 × 18650 holder | Under the floor, cells facing down | 2 velcro straps through the 4 slots |
| Buck converter | Under the floor, in front of the battery | Foam tape |
| Nano + expansion board | On the 4 floor pads, USB to the rear | Foam tape |
| Buzzer | On the floor, rear right | Double-sided tape |
| DRV8833 (tail motor driver) | On the floor at the rear, just left of the buzzer, pins up | Foam tape |
| Roof cover (printed, orange) | On top, the neck at the front | 4 × M3 × 10 into the corner posts |
| TT gear motor | Under the roof at the rear, shaft up through the big hole | 2 × M3 × 25 from the top + 2 nuts |
| Neck servo (SG90) | In the roof's front window, from the top, shaft up | 2 ear screws |
| Rocker switch, HC-05 | Switch clips into the roof; HC-05 taped under the roof | — |
| Crank + tail (printed) | Crank on the motor shaft, tail on the pivot boss | M3 × 10 pivot screw |
| 4 × knee servo (MG90S) | In the thighs, pushed in from the outer face | 2 ear screws each |
| 4 thighs, 4 shins (printed) | On the hip and knee servo shafts, from the outside | The horn screw |
| HC-SR04 + head (printed) | Eyes slide into the head from behind, head on the neck servo | Zip tie + horn screw |

![Which part goes where](Images/guide/guide_00_parts_map.png)

### Step 1: Hip servos into the side walls

![Step 1: hip servos](Images/guide/guide_01_hip_servos.png)

Push each hip servo into its window **from the outside**, shaft pointing outward and near the top.
The ears rest on the outer face of the wall. Fix with the 2 ear screws into the pilot holes. The
cable stays inside the chassis and runs along the floor to the board.

> **Servo screws:** the pilot holes are 2.0 mm, sized for the small M2 self-tapping screws that come with SG90 / MG90S servos.
> Turn each screw in slowly and straight, and stop as soon as the ear is held: PLA is hard and a tiny screw snaps easily.
> Still hard to turn? Open the hole with a 2 mm drill, or set `PILOT = 2.1` in `CAD/dog_generator.py` and reprint.
> Too loose? Set it to 1.9 mm.

### Step 2: Battery and buck converter

![Step 2: battery and buck converter](Images/guide/guide_02_battery_buck.png)

Underneath the floor: the battery holder in the middle (cells facing down so you can change them),
held by 2 velcro straps through the 4 slots. **Set the buck converter to 5.0 V before you connect
anything to it**, then stick it with foam tape in front of the battery. The power wires go up
through the hole in the floor.

### Step 3: Nano expansion board, buzzer and motor driver

![Step 3: board](Images/guide/guide_03_board.png)

Stick the expansion board on the 4 raised pads with foam tape, Nano USB towards the rear (it reaches
the hole in the back wall, so you can upload without opening the dog). The straps pass under the
board. Stick the buzzer on the floor, rear right. Stick the **DRV8833** on the floor just left of the
buzzer, pins up, with foam tape. Keep its plugs low: the tail motor hangs above it once the roof is on.

### Step 4: Under the roof

![Step 4: roof](Images/guide/guide_04_roof.png)

- **TT motor:** shaft up through the big hole at the rear of the roof, gearbox underneath. 2 × M3 × 25
  from the top (the heads sit in the counterbores) with 2 nuts under the gearbox. Some TT gearboxes
  have a small plastic locating peg beside the shaft: if it stops the motor sitting flat, snip it off.
- **Neck servo:** drops into the front window from the top, shaft up, ears on the roof, 2 ear screws.
- **Switch:** clips into its cut-out from the top.
- **HC-05:** double-sided tape under the roof, on the right.

### Step 5: Crank and tail

![Step 5: tail](Images/guide/guide_05_tail.png)

Press the crank onto the motor shaft (the D-shaped hole only fits one way). It should be a snug push fit.
If it is too tight, open the hole with a 5.5 mm drill turned by hand. If it is loose, add a drop of glue, or make
`SHAFT_D` and `SHAFT_FLAT` 0.1 mm smaller in `dog_generator.py` and reprint. Put the tail lever over
the pivot boss with the crank pin in its slot and screw the M3 × 10 into the boss: **snug, not
tight**, the tail must swing freely. Turn the motor shaft by hand: the tail wags about ±19°.

### Step 6: Knee servos into the thighs

![Step 6: knee servos](Images/guide/guide_06_knee_servos.png)

Push each knee servo into a thigh **from the outer face** (the flat side without ribs), shaft at
the knee end pointing out. Fix with the 2 ear screws. Make all 4 the same.

### Step 7: Wire, upload, centre all 9 servos

![Step 7: wiring](Images/guide/guide_07_wiring.png)

1. **Wire everything** as in section 5. Plug in the 9 servos (S-V-G: orange signal wire on **S**,
   brown on **G**): front-left hip D2, knee D3 · front-right hip D4, knee D5 · rear-left hip D6,
   knee D7 · rear-right hip D8, knee D9 · neck D10. The knee servo cables come in through the
   notches at the top of the side walls. Do not fit the thighs and shins yet.
2. **Upload the sketch** (section 7). Switch on. The dog chirps and the servos move to the
   **stand** pose. This is **not** the position for fitting the legs. If you fit them now, they
   point in odd directions later.
3. **Set every servo to 90°.** Keep the USB cable plugged in and open the Serial Monitor at
   **9600 baud**. Type `C` and press Enter. (If the HC-05 is already connected, you can tap
   **CALIBRATE** in the app instead.) All 9 servos turn to **90°**, the middle of their travel, and
   stay there.
4. Leave the dog switched on until the head is fitted (step 10). Do not turn any servo shaft by hand.
   If the dog switches off or resets, send `C` again before you fit the next leg.

![What 90° means on an SG90 servo](Images/guide/guide_07_servo_90.png)

**Why the sketch sets 90° for you:** 90° is halfway between the servo's two ends. You can't see it by
looking at the servo: the shaft looks the same at every angle, and a horn fits on in any direction.
So never turn the shafts yourself. Send `C`, then fit each part so that, with every servo at 90°:

- each **thigh** points **straight down**,
- each **shin** points **straight forward**, level with the floor,
- the **head** looks **straight ahead**.

The horn can only sit on a spline tooth (about 15° apart), so pick the closest one. You fix the last
few degrees later with `TRIM` (section 8).

### Step 8: Fit the thighs (power ON, servos at 90°)

![Step 8: thighs](Images/guide/guide_08_thighs.png)

**Lift the dog onto a box** so the legs hang free. Check that you have sent `C` (step 7) and the
servos are holding still at 90°. Press a horn into the pocket on the inner face of
each thigh and push it onto the hip servo's shaft so the thigh points **straight down**. Turn the horn
one spline tooth at a time until it is as close as possible. Fix with the horn screw from the outside.

### Step 9: Fit the shins (power still ON, servos at 90°)

![Step 9: shins](Images/guide/guide_09_shins.png)

Do not move the thighs or switch off. Press a horn into each shin's pocket and push it onto the knee servo's shaft so the shin points
**straight forward**, level with the floor. Fix with the horn screw. When the dog stands up, the
knees bend backwards like a real dog's.

### Step 10: Eyes into the head, head onto the neck

![Step 10: head](Images/guide/guide_10_head.png)

Plug the 4 jumper wires onto the HC-SR04 pins. Slide the HC-SR04 into the head **from the back**,
pins down, eyes into the 2 holes, until it stops. Hold it with a zip tie through the 2 side slots.
With the neck servo still at 90° (send `C` again if the dog was switched off), press the neck horn
into the pocket under the chin, set the head on the neck servo **facing straight forward** and fix it
with the horn screw (the screwdriver goes through the hole in the top of the head). Leave
a loose loop in the 4 wires so the head can turn ±70°.

### Step 11: Roof on

![Step 11: roof](Images/guide/guide_11_roof.png)

Wire the switch, the HC-05, the eyes and the tail motor (into the DRV8833's OUT1 / OUT2) (section 5). Put the roof on with the head
at the front and fix it with 4 × M3 × 10 into the corner posts.

![Finished robot](Images/guide/guide_12_finished.png)

**Finally, run the joint test and trim the servos** (section 8) so it stands level.

## 7. Arduino code

1. Open `Arduino/NafsanDogR1/NafsanDogR1.ino` in the Arduino IDE (`Servo` library is built in).
2. Board: **Arduino Nano**. Processor: **ATmega328P (Old Bootloader)** for most clones. If the
   upload fails, try **ATmega328P**.
3. **Unplug the HC-05 / HM-10 (or its TXD wire) while uploading.** It shares D0/D1 with USB. Plug it back in after.
4. Upload. You can test without the phone: open the Serial Monitor at 9600 baud and type `P`, `F`, `S`, `W`.

**Behaviour**

- **Manual:** hold a direction in the app. The dog walks while you hold and stops when you let go.
- **Auto avoid:** it walks forward. If something is closer than 25 cm it stops, barks, looks left and
  right, and turns towards the more open side (or backs off if both are blocked).
- **Follow me:** hold your hand in front of its eyes. Closer than 12 cm it backs off, 12–20 cm it
  stands and wags, further away (up to 50 cm) it walks towards you.
- **Failsafe:** the app repeats the held button every 200 ms. If the phone disconnects, the dog stops within 0.7 s.
- **Telemetry:** the app shows the distance the eyes see and the battery voltage (if the A6 divider is
  fitted). It warns `LOW!` below 6.4 V.
- **Joint limits:** thigh –85° … +30° (rear thighs ≤ –10°), knee 20° … 160°, head ±70°.
  `check_fit.py` tests this whole range for collisions, and every trick key-frame and the walking path.

**Commands** (single characters, 9600 baud). Generic "Bluetooth RC car" apps work for F/B/L/R/S and the curves.

| Key | Action | Key | Action |
|---|---|---|---|
| F B L R S | forward, back, turn left, turn right, stop | G I H J | curves: fwd-left, fwd-right, back-left, back-right |
| 0–9, q | speed slow … fast | U u | body higher / lower |
| K k | trot / walk gait | P | stand |
| O Z | sit / lie down | X | give paw |
| Y E | play bow / dance | Q z | happy (wag + bark + bounce) / push-ups |
| < > ^ | look left / right / straight | T | look around |
| W w | tail wag on / off | V v | bark on / off |
| A N M | auto-avoid / follow me / manual | C | calibrate: every servo to 90° (dog on a box!) |
| ! | joint test | D | stop everything |

## 8. Joint test and trimming (after assembly)

**Lift the dog onto a box first** so the legs hang free.

**1. Joint test** — send `!` (or tap **JOINT TEST**). Each joint in turn swings 25° and back twice,
with a beep: FL hip, FL knee, FR hip, FR knee, RL hip, RL knee, RR hip, RR knee, then the head.
Every **thigh must swing forward** (towards the head), every **shin must swing forward**, and the
**head must turn left**. If one moves the wrong way, flip its sign in `DIR[9]` in the sketch and
upload again. The defaults (`-1, -1, 1, 1, -1, -1, 1, 1, 1`) are right for most SG90 / MG90S
servos mounted as described: the left and right legs are mirror images.

**2. Calibrate** — send `C` (or tap **CALIBRATE**). Every servo goes to 90°:

- Each thigh should point straight down.
- Each shin should point straight forward, level.
- The head should look straight ahead.

A spline tooth is about 15–17°, so some joints will be a few degrees off. Correct them in the sketch:
`TRIM[9]` (degrees, order FL-hip, FL-knee, FR-hip, FR-knee, RL-hip, RL-knee, RR-hip, RR-knee, neck). Upload again.

**3. Stand** — send `P` and put the dog on the floor. All 4 feet should touch, body level.

## 9. Phone app (Android, or iPhone with an HM-10)

1. Go to **https://ai2.appinventor.mit.edu** (free, sign in with a Google account).
2. **Projects → Import project (.aia) from my computer** → `PhoneApp/NafsanDog_Controller.aia`.
3. **Build → Android App (.apk)**, scan the QR code with your phone and install it.
   (Or install **MIT AI2 Companion** to try it live without building.)
4. Pair the HC-05 in the phone's **Settings → Bluetooth** (PIN **1234** or 0000).
5. Open **NAFSAN Dog**, tap **CONNECT**, pick the HC-05. On Android 12+, allow "Nearby devices".

The screen has:

- **D-pad:** forward, back, turn left / right and 4 curves. Hold to walk, ■ to stop.
- **Speed slider** (1–10).
- **Tricks:** STAND, SIT, LIE DOWN, GIVE PAW, PLAY BOW, HAPPY, DANCE, PUSH-UPS, and BARK (hold).
- **Head and tail:** ◀ HEAD, HEAD ●, HEAD ▶, LOOK AROUND, and TAIL (wag on / off).
- **Modes:** MANUAL, AUTO AVOID, FOLLOW ME.
- **Body:** BODY ▼ / ▲ and GAIT (trot or walk).
- **Setup:** CALIBRATE, JOINT TEST, STOP ALL.
- **Live readout:** the distance the eyes see and the battery voltage.

### iPhone, or Android with an HM-10: the NAFSAN Robots app

iPhones can't talk to an HC-05 / HC-06; Apple only lets apps use Bluetooth LE. Fit an **HM-10** module instead
(see Wiring) and use the free **NAFSAN Robots** app (coming to the App Store and Google Play). It also works on
Android.

1. Switch the robot on. **Don't** pair the HM-10 in the phone's Bluetooth settings, because the app connects to
   it directly.
2. Open **NAFSAN Robots**. Pick **Robot Dog** as the robot and **Arduino** as the brain, then pick
   **HM-10** as the Bluetooth module.
3. Tap **CONNECT**, wait a few seconds and tap **HMSoft** (or **BT05**) in the list. The status turns green,
   and the HM-10's LED stops blinking.

The robot's controls are the same as in the Android app above.

## 10. Changing the design

```
cd CAD
pip install manifold3d numpy pillow
python dog_generator.py        # parts + pictures (CAD/build, Images)
python check_fit.py            # must end with "ALL CHECKS PASSED"
python bed_layouts.py          # print beds -> STL/
python colour_parts.py         # 220 mm plate, 3 colour STLs -> STL/by_colour/
python design_sheet.py         # 2D design sheet -> Images/
python dog_wiring.py           # wiring diagram -> Images/
python assembly_guide.py       # step-by-step pictures -> Images/guide/ (a few minutes)
python kit_photo.py            # electronics kit picture -> Images/dog_electronics_kit.png
python animate.py              # 3D animation -> Images/dog_animation.mp4 + .gif (about 1 hour, needs ffmpeg)
python build_guide_pdf.py      # this README -> "Nafsan Dog Robot R1 - Build Guide.pdf" (needs Chrome or Edge)
cd ../PhoneApp
python build_aia.py            # phone app -> NafsanDog_Controller.aia
```

**What `check_fit.py` tests (118 checks, all passing, see `CAD/check_fit_report.txt`):**

- **Parts:** every printed part is one solid piece.
- **Servos:** all 9 servos fit their windows with 0.3 mm clearance, can be pushed in, and every ear screw lines up with a solid pilot hole.
- **Horns:** each horn fits its pocket, has no more than 0.45 mm play and is locked against turning. Every horn screw can be reached with a screwdriver.
- **Roof, motor and tail:** the roof screws line up with the corner posts, the TT motor and its screws fit and clear the board, the crank pin drives the tail through a full turn with the tail clear of the roof, and the pivot screw grips the boss.
- **Head:** the HC-SR04 (with its plugs) slides into the head and is held there, the eyes stick out of their holes, and the zip tie fits.
- **Assembly:** nothing clashes in the assembled dog (servos, battery, buck, board and plugs, DRV8833 and its plugs, switch, HC-05, motor, screws). Run with 3 board sizes: 60 × 56, 69 × 54 and 53 × 42 mm.
- **Motion:** each leg moves through its whole firmware range without hitting the body or its own servo; neighbouring legs never touch each other; the head turns ±70° and the tail makes a full cycle without hitting anything.
- **Brick studs:** the studs are the standard brick size on the 8 mm grid, and a 1 × 2 brick on the roof, front, back or under the body sits flat and stays clear of the battery, head, tail and all 4 legs through their whole range.
- **Standing and the sketch:** all 4 feet on the ground, 33 mm clearance, the sketch's geometry and joint limits match the model, the walking path at every speed and body height stays inside the tested range, every trick key-frame is reachable, sitting tilts nose-up, lying puts the belly down, and the dog stays balanced on 3 legs while giving the paw.

## 11. Troubleshooting

| Problem | Fix |
|---|---|
| Upload fails | Unplug the HC-05 TXD wire. Try the other Nano processor option. |
| Nano resets when the legs move or the tail starts, servos twitch | The servos need the buck's 5 V (3 A+) and the capacitor. Check that all grounds are joined. Charge the cells. |
| No response from the app | HC-05 TXD → D0, RXD → D1 through the divider. Baud 9600. Its LED blinks slowly once connected. |
| Legs point in odd directions after switch-on | The legs were fitted when the servos were not at 90°. Send `C`, take out the horn screws and refit each leg as in steps 8 and 9 (thigh down, shin forward). Then run the joint test (section 8). |
| A leg moves the wrong way | Run the joint test (`!`) and flip that joint's `DIR` sign (section 8). |
| Walks in circles / a leg drags | Check the trims (section 8). In calibrate pose all thighs straight down, all shins level. |
| Sags, can't stand up, servos hot | Use MG90S servos for the legs. Lower the body (`u`). Check the battery is charged. |
| Tail doesn't wag | Check IN1 on A0 S, IN2 on A2 S, VCC / GND on A0 V / G, and the motor on OUT1 / OUT2. Still nothing? Link the DRV8833's EEP to VCC. Test: send `W`. The pivot screw may be too tight. |
| Eyes always read 0 or -- | TRIG on D11, ECHO on D12, VCC and GND the right way round. Check the wires didn't pull out when the head turned. |
| Slips on smooth floors | Add rubber tips to the feet. Use the walk gait and a slower speed. |
| The app can't find the HM-10 | Turn Bluetooth on, and on Android also allow "Nearby devices" (on older phones, Location). The module shows as **HMSoft**, **BT05** or **JDY-08**; don't pair it in Settings. Its LED blinks while waiting and stays on once connected. |

## Licence

© 2026 NAFSAN ROBOTICS. The whole project (3D designs, STL files, pictures, this guide and all code
in `CAD/`, `Arduino/` and `PhoneApp/`) is licensed **CC BY-NC-SA 4.0**: free to build, change and
share for **non-commercial** use, with credit, under the same licence. Selling printed parts, kits
or robots made from these files needs written permission. See [LICENSE](LICENSE).

Arduino is a trademark of Arduino SA. NAFSAN ROBOTICS is not connected with or endorsed by Arduino. LEGO® is a trademark of the LEGO Group, which does not sponsor or endorse this project.
