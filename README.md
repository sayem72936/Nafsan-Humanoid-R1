# NAFSAN HUMANOID R1 – 3D-printed two-legged walking robot

![NAFSAN HUMANOID R1](Images/humanoid_iso.png)

A small two-legged robot that walks, turns on the spot, moonwalks, waves, dances and avoids obstacles
on its own. It is a small two-legged (biped) walker with arms. It runs on an **Arduino Nano on a
Nano expansion board** and moves on **6 SG90 micro servos** (2 hips, 2 ankles, 2 arms). It sees with
an **HC-SR04** (the eyes in its face) and is driven from an **Android phone over Bluetooth**.

![The humanoid walking (from the animation)](Images/humanoid_animation_preview.gif)

**▶ Watch the 3D animation:** [Images/humanoid_animation.mp4](Images/humanoid_animation.mp4) (51 s).

- It shows the parts going together, then the walk, the spin, the moonwalk, the wave, hands up, the dance and auto avoid.
- The joints are driven by a copy of the Arduino sketch.
- The body is placed by a simple balance simulation, so it rocks and shuffles the way the real robot does.

| Folder | What's inside |
|---|---|
| `STL/` | **The print files: 2 beds for a 200 × 200 mm printer**, already laid out in print orientation, plus previews. `STL/single_parts/` has each part alone, for reprints. |
| `CAD/` | Parametric source (Python). `humanoid_generator.py` = the parts, `check_fit.py` = fit, collision and balance tests, `bed_layouts.py` = print beds. `check_fit_report.txt` (in the main folder) = the latest test result. |
| `Arduino/NafsanHumanoidR1/` | Arduino Nano sketch. It compiles cleanly: 11.9 KB flash, 485 B RAM. |
| `PhoneApp/NafsanHumanoid_Controller.aia` | Android controller app (MIT App Inventor project). `build_aia.py` regenerates it. |
| `Images/` | Rendered views, bed previews, the 2D design sheet (`humanoid_2D_design_sheet.png` / `.svg`), the wiring diagram (`humanoid_wiring_diagram.png` / `.svg`), the step-by-step assembly pictures (`guide/`) and the 3D animation (`humanoid_animation.mp4`). |
| `NAFSAN Humanoid R1 - Build Guide.pdf` | **This guide as a printable PDF**, with all the pictures. `CAD/build_guide_pdf.py` rebuilds it after you edit this README. |

---

## 1. How it works

Six servos, three on each side:

- **Hip servo** (hangs under the body floor, shaft down): turns the whole leg left or right.
- **Ankle servo** (inside the leg, shaft forward): tilts the foot, so the robot rocks from one foot to the other.
- **Arm servo** (in the side wall, shaft outward): swings the arm forward and up.

It walks the way small two-legged servo robots do:

1. The ankles rock the robot onto one foot.
2. The hips swing the free leg forward.
3. Then it rocks onto the other foot and repeats.

Every move is a set of smooth sine waves, one per joint, a common method for small servo walkers. Both legs
are the same part, both arms are the same part, and the feet come as a left and a right.

| Waving | Walking pose | Inside (lid off) |
|---|---|---|
| ![waving](Images/humanoid_waving.png) | ![walking](Images/humanoid_walking_pose.png) | ![inside](Images/humanoid_inside.png) |

**Main sizes and weight**

- Body: 67 × 90 × 78 mm, plus a 3 mm lid.
- Whole robot: 77 × 129 × 128 mm (length × width with the arms × height).
- Weight: about 330 g with the batteries.
- The centre of mass sits 71 mm above the floor. Standing, it is 19 mm inside the edge of the feet.

### Studs that fit LEGO® bricks: 2 × 4 on top, 2 × 4 underneath

- **On top: 8 studs** (2 × 4), standard 4.8 mm studs on the standard 8 mm brick grid, in the roof, in front of the NAFSAN text. The lid prints roof-down, so the studs stand in a pocket 1.8 mm deep with their tops level with the roof: the roof still prints flat, without supports. Push a 2 × 4 LEGO® brick or plate into the pocket, then build as big as you like on top of it.
- **Underneath: 8 sockets** (2 × 4), under the floor, between the two hip servos (a brick there stays clear of the legs). They take the studs of a 2 × 4 brick or plate from below. (Studs pointing down can't print, because the floor lies on the print bed.)
- Eight points hold far better than two, so the mount carries bigger builds: a rider, a sensor holder, a flag, a cargo box, a trailer hitch or your own add-on.
- Too tight or too loose with your bricks? Change `STUD_D` (studs) or `SOCKET_D` (sockets) in `CAD/lego.py` and re-run the generator; the notes at the top of that file say which way to go. `check_fit.py` checks that both spots are flat and solid and that a 2 × 4 brick on them stays clear of everything that moves.

### 2D design sheet

All views to scale with the main dimensions, and every part numbered (`Images/humanoid_2D_design_sheet.png`, or the `.svg` to zoom or print sharp):

![2D design sheet](Images/humanoid_2D_design_sheet.png)

## 2. Parts list

| Qty | Part | Notes |
|---|---|---|
| 1 | Arduino Nano (ATmega328P) | A clone is fine |
| 1 | Nano expansion board / Nano I/O shield with 3-pin S-V-G servo headers | Tested sizes: 53 × 36, 60 × 56 and 69 × 54 mm |
| 6 | SG90 micro servo (9 g), each with its single-arm horn and screws | MG90S (metal gears) is a drop-in upgrade, good for the 2 hips |
| 1 | Bluetooth module: **HC-05 / HC-06** (Android only) **or HM-10** (iPhone and Android) | |
| 1 | HC-SR04 ultrasonic sensor | The eyes |
| 1 | 2 × 18650 battery holder (about 77 × 41 × 21 mm) + 2 × 18650 cells | 7.4 V |
| 1 | 5 V buck converter, **3 A or more**: an MP1584EN 3 A mini, a 5 V 3 A RC UBEC, or an XL4015 | Powers the servos. The Nano board's own regulator is too weak for 6 servos. |
| 1 | KCD1 mini rocker switch (cut-out 19 × 13 mm) | In the lid |
| 1 | 470–1000 µF / 10 V capacitor | Across the servo power rail, stops resets |
| 1 + 1 | 1 kΩ + 2 kΩ resistor | HC-05 RX divider (**needed**) |
| 2 | 10 kΩ resistor | Battery voltage sensing (optional) |
| 1 | Passive buzzer | Beeps and horn (optional) |
| 4 | M3 × 10 screws | Lid to body (they cut their own thread in the corner posts) |
| 12 + 6 | M2 self-tapping ear screws + horn screws | Included with the servos |
| 1 | Velcro strap, 16 mm wide, about 25 cm | Holds the battery holder |
| — | Double-sided foam tape, Dupont jumper wires (F-F), thin hook-up wire | |
| 2 | Optional: rubber strips or silicone pads under the feet | Better grip on smooth floors |

## 3. Printing

Two jobs. Both files are in `STL/`, laid out for a **200 × 200 mm bed** (each layout fits inside 190 × 190 mm), every part in its print orientation:

| File | On the bed | Layout | Supports |
|---|---|---|---|
| `NAFSAN_HUMANOID_BED_1_body_lid_tray.stl` | Body (floor down) + lid (top down) + tray | 142 × 155 × 78 mm | none |
| `NAFSAN_HUMANOID_BED_2_legs_feet_arms.stl` | 2 legs + left foot + right foot + 2 arms | 119 × 106 × 28 mm | none |

| Bed 1 | Bed 2 |
|---|---|
| ![bed 1](Images/bed_1_layout.png) | ![bed 2](Images/bed_2_layout.png) |

**Settings:** PLA or PETG, 0.2 mm layers, 3 walls, 25 % infill (use 40 % for the legs, feet and arms if
your slicer allows per-object settings). No supports, no brim needed.

- The horn pockets of the legs face the bed. Turn on elephant-foot compensation (or use a light
  first-layer squish) so the pockets keep their size.
- The NAFSAN / HUMANOID R1 lettering is on the first layer of the lid. Level the bed well.
- The eye holes and the servo windows in the body walls bridge fine without supports.

## 4. Measure first (2 minutes with calipers)

SG90 servos and horns differ slightly between makers. The defaults are typical. If yours differ, change
the number at the top of `CAD/humanoid_generator.py`, then run the scripts again (section 10).

| Parameter | Default | What it is |
|---|---|---|
| `SV_L`, `SV_W` | 22.8, 12.2 | Servo case length and width |
| `FL_Z` | 15.9 | Case bottom to the underside of the mounting ears |
| `FL_HOLE` | 27.8 | Distance between the 2 ear screw holes |
| `HORN_ARM` | 15.0 | Horn centre to the centre of the rounded arm tip |
| `HORN_ROOT_W`, `HORN_TIP_W`, `HORN_T` | 5.8, 4.0, 1.6 | Horn arm width at the hub, at the tip, and thickness |
| `HORN_FIT`, `SV_FIT` | 0.2, 0.3 | Clearances. Raise them if the horn or the servo is too tight. |
| `BATT` | 77, 41, 21 | Battery holder length, width, height |

**Quick test:** print one leg first (6 g). Then check two things:

- A horn presses into the pocket on top.
- A servo slides into the leg from behind.

If both fit, print everything.

## 5. Wiring

![Wiring diagram](Images/humanoid_wiring_diagram.png)

For a sharp version you can zoom or print, open `Images/humanoid_wiring_diagram.svg` (regenerated by
`CAD/humanoid_wiring.py`). The HC-SR04, buzzer and HC-05 take their 5 V and GND from the V / G pins of
the headers they plug into. That makes every connection a plug on the expansion board.

**Power**

```
 BATTERY + ──► lid SWITCH ──► BUCK IN+        BUCK OUT+ (5.0–5.2 V) ──► expansion board servo "V" rail
 BATTERY – ─────────────────► BUCK IN–        BUCK OUT– ─────────────► expansion board GND
                                             + 470–1000 µF capacitor across V and GND
```

- **Set the buck to 5.0–5.2 V with a multimeter BEFORE you connect it.**
- Feed the 5 V into the **V** and **G** pins of the free D13 header, or into the board's servo-power
  terminal if it has one. That also powers the Nano.
- Do not use the board's DC jack at the same time.
- If your board has a jumper that selects where the servo V rail gets power, set it to the external/5 V input.

**Signals**

| From | To | Note |
|---|---|---|
| **Left hip** servo | D2 | Servo plugs: brown = G, red = V, orange = S |
| **Right hip** servo | D3 | |
| **Left ankle** servo | D4 | |
| **Right ankle** servo | D5 | |
| **Left arm** servo | D6 | |
| **Right arm** servo | D7 | |
| HC-SR04 VCC / TRIG / ECHO / GND | D10 V / D10 S / D11 S / D11 G | |
| HC-05 VCC / GND | D0 V / D0 G | |
| HC-05 **TXD** | **D0 S (RX)** | |
| HC-05 **RXD** | **D1 S (TX) through a divider** | D1 S → 1 kΩ → RXD, and RXD → 2 kΩ → D1 G (5 V → 3.3 V) |
| Buzzer + / – | D12 S / D12 G | Optional |
| Battery + (after the switch) | 10 kΩ → **A6** → 10 kΩ → GND | Optional: battery voltage in the app |

**HM-10 instead of the HC-05 (for iPhones):** connect it exactly the same way: the same four wires on the same pins, with the same divider on RXD, at the same 9600 baud. The Arduino code doesn't change. Choose an HM-10 (or a BT05 / JDY-08 clone) on a breakout board marked VCC 3.6–6 V, so it can run from 5 V.


**Left and right mean the robot's own left and right.** When it faces you, its left side is on
your right. Label each servo cable (HIP-L, ANK-R …) before you build. It saves a lot of guessing.

## 6. Assembly

**Tools:** small Phillips screwdriver, soldering iron, side cutters, multimeter.

### Which part goes where

| Part | Where it goes | Fixed with |
|---|---|---|
| Body (printed, orange) | The main box. Everything else is fitted into it or onto it. | — |
| 2 × SG90 hip servo | In the 2 floor windows from below, shaft down, case towards the front | 2 ear screws each, from below |
| 2 × 18650 holder | Standing on its side against the back wall | Velcro strap through the 2 floor slots |
| Buck converter, HC-05 | On the floor: buck in the middle, HC-05 at the front | Foam tape |
| 2 × SG90 arm servo | In the side-wall windows from outside, shaft outward | 2 ear screws each, into the wall ribs |
| HC-SR04 | Behind the face, eyes through the 2 holes | Held by the holes and the tray's front edge |
| Tray (printed) | On the 2 ledges inside the side walls | Held down by the lid pins |
| Nano + expansion board | On the tray, Nano USB to the right (USB hole in the right wall) | Foam tape |
| 2 legs (printed) | On the hip servo shafts, pointing forward | The horn screw, from below |
| 2 × SG90 ankle servo | Into the legs from behind, shaft forward and outward | 2 ear screws each, from behind |
| Left foot, right foot (printed) | On the ankle shafts, the wide side outward | The horn screw, from the front |
| 2 arms (printed) | On the arm servo shafts | The horn screw, from outside |
| Lid (printed) + switch | On top, NAFSAN text read from the front | 4 × M3 × 10 into the corner posts |

![Which part goes where](Images/guide/guide_00_parts_map.png)

### Step 1: Hip servos into the floor

![Step 1: hip servos](Images/guide/guide_01_hip_servos.png)

Turn the body upside down. Push each hip servo case up into its floor window. The shaft points
**down** and sits towards the middle of the robot, and the case points towards the front. The ears
lie flat under the floor. Fix each one with its 2 ear screws from below. Feed the cable up into the
body through the small hole next to it.

### Step 2: Battery, buck converter and HC-05

![Step 2: battery, buck converter, HC-05](Images/guide/guide_02_battery_buck.png)

1. Stand the battery holder on its side against the **back** wall. Hold it with the velcro strap
   through the 2 floor slots.
2. **Set the buck converter to 5.0 V before you connect anything to it.** Then stick it with foam
   tape on the floor in the middle.
3. Stick the HC-05 at the front of the floor.
4. Keep the cables low and tidy: the tray goes on top in step 5.

### Step 3: Arm servos into the side walls

![Step 3: arm servos](Images/guide/guide_03_arm_servos.png)

Push each arm servo into its side window from outside. The shaft points **outward**, at the back end
of the window. The ears lie flat on the outside of the wall. Fix each one with its 2 ear screws into
the ribs inside the wall. The cables stay inside.

### Step 4: HC-SR04 eyes behind the face

![Step 4: HC-SR04](Images/guide/guide_04_sr04.png)

1. Plug a 4-wire cable onto the HC-SR04 pins.
2. Lower it in behind the face, pins **down**.
3. Push it forward until the two eyes stick out through the holes in the face. The tray locks it in
   place in the next step.

### Step 5: Tray and Nano expansion board

![Step 5: tray and board](Images/guide/guide_05_tray_board.png)

1. Stick the expansion board (with the Nano plugged in) on the tray with foam tape. The Nano's USB
   goes to the **right**.
2. Lead the cables up through the slots in the tray.
3. Drop the tray onto the 2 ledges. Its front edge stops the HC-SR04 from sliding back, and the USB
   socket lines up with the hole in the right-hand wall.

### Step 6: Wire, upload, centre the servos

![Step 6: wiring](Images/guide/guide_06_wiring.png)

1. **Wire everything** as in section 5 and plug in the 6 servos. On each plug, the orange signal wire
   goes on **S** and the brown wire on **G**. The ankle servos are not in the legs yet, but plug them in now.
2. **Upload the sketch** (section 7) and switch on. The robot chirps twice.
3. Connect the phone app and tap **CALIBRATE** (or send `C`). Every servo goes to 90°.
4. Leave it switched on for steps 7 to 9, so the horns go on at exactly 90°.

### Step 7: Legs and ankle servos

![Step 7: legs and ankle servos](Images/guide/guide_07_legs.png)

1. Press a horn into the pocket on top of each leg.
2. Push the leg onto its hip servo's shaft so that the leg points **straight forward** (front wall at
   the front). Turn the horn one spline tooth at a time until it is as close as possible.
3. Fit the horn screw from below, **before** the ankle servo goes in.
4. Slide the ankle servo into the leg from behind. The case goes through the front window, and the
   shaft points forward, on the **outer** side of the leg.
5. Fix it with its 2 ear screws from behind.

### Step 8: Feet

![Step 8: feet](Images/guide/guide_08_feet.png)

1. Press a horn into the pocket on the back of each foot, with the horn arm pointing **down**.
2. Push the foot onto the ankle shaft so that the sole is flat and the toes point forward.
3. Fix it with the horn screw from the front.

The feet are a left and a right: the wider half of the sole goes on the **outside**.

### Step 9: Arms

![Step 9: arms](Images/guide/guide_09_arms.png)

1. Press a horn into each arm's pocket.
2. Push the arm onto its arm servo's shaft so that it points **straight forward** (that is 90° in
   the calibrate pose).
3. Fix it with the horn screw from outside.

### Step 10: Lid on

![Step 10: lid](Images/guide/guide_10_lid.png)

1. Press the switch into the lid and wire it (section 5).
2. Put the lid on with the NAFSAN text reading from the front. Its 3 pins press the tray down.
3. Fix it with 4 × M3 × 10 into the corner posts.

![Finished robot](Images/guide/guide_11_finished.png)

**Finally, trim the servos** (section 8) so it stands straight.

## 7. Arduino code

1. Open `Arduino/NafsanHumanoidR1/NafsanHumanoidR1.ino` in the Arduino IDE. The `Servo` library is built in.
2. Board: **Arduino Nano**. Processor: **ATmega328P (Old Bootloader)** for most clones. If the
   upload fails, try **ATmega328P**.
3. **Unplug the HC-05 / HM-10 (or its TXD wire) while uploading.** It shares D0/D1 with USB. Plug it back in after.
4. Upload. You can test without the phone: open the Serial Monitor at 9600 baud and type `F`, `S`, `W`.

**Behaviour**

- **Manual:** hold a direction in the app. The robot walks while you hold and stops when you let go.
- **Auto avoid:** it walks forward. If something is closer than 20 cm, it beeps, walks back for 3
  steps, turns a random way for 4 steps and carries on.
- **Failsafe:** the app repeats the held button every 200 ms. If the phone disconnects, the robot stops within 0.7 s.
- **Telemetry:** the app shows the distance the eyes see and the battery voltage (if the A6 divider is fitted).
- **Joint limits:** hips and ankles ±30°, arms 5° … 175°. `check_fit.py` tests this whole range for collisions.
- **Smooth moves:** every move fades in from the pose the robot is in, so switching moves never makes it jump.

**Commands** (single characters, 9600 baud). Generic "Bluetooth RC car" apps work for F/B/L/R/S.

| Key | Action | Key | Action |
|---|---|---|---|
| F B L R S | forward, back, turn left, turn right, stop | Y T | moonwalk left / right |
| 0–9, q | speed slow … fast | P | home pose (stop everything) |
| W U | wave / hands up | E Z J | dance / swing / bounce |
| A M | auto-avoid / manual | V v | horn on / off |
| C | calibrate: every servo to 90° | X | servo test: each joint moves in turn |
| D | stop everything, horn off | # | sent by the app: failsafe + telemetry on |

## 8. Trimming (after assembly)

Send `C` (or tap **CALIBRATE**). Every servo goes to 90°. Look at the robot:

- Both legs point straight forward.
- Both soles are flat on the floor.
- Both arms point straight forward.

A spline tooth is about 17°, so some joints will be a few degrees off. Correct them in the sketch:
`TRIM[6]` (degrees, in the order hip L, hip R, ankle L, ankle R, arm L, arm R). Upload again.

**Direction test:** send `X` (or tap **SERVO TEST**). The robot moves one joint at a time:

1. the left hip, then the right hip: the toes should turn to the robot's **left**;
2. the left ankle, then the right ankle: the **left edge** of the foot should go up;
3. the left arm, then the right arm: the arm should come **up in front**.

If a joint moves the other way, flip its sign in `DIR[6]` and upload again. With SG90s mounted as
described the defaults are right.

## 9. Phone app (Android, or iPhone with an HM-10)

1. Go to **https://ai2.appinventor.mit.edu** (free, sign in with a Google account).
2. **Projects → Import project (.aia) from my computer** → `PhoneApp/NafsanHumanoid_Controller.aia`.
3. **Build → Android App (.apk)**, scan the QR code with your phone and install it.
   (Or install **MIT AI2 Companion** to try it live without building.)
4. Pair the HC-05 in the phone's **Settings → Bluetooth** (PIN **1234** or 0000).
5. Open **NAFSAN Humanoid**, tap **CONNECT**, pick the HC-05. On Android 12+, allow "Nearby devices".

The screen has:

- **D-pad:** forward, back, turn left/right, stop. Hold to walk.
- **Moonwalk buttons:** slide sideways to the left or right while you hold.
- **Speed slider** (1–10).
- **Action buttons:** WAVE, HANDS UP, DANCE, SWING, BOUNCE, HORN.
- **Mode buttons:** MANUAL, AUTO AVOID, HOME.
- **CALIBRATE and SERVO TEST** (section 8).
- **Live readout:** the distance the eyes see and the battery voltage.

### iPhone, or Android with an HM-10: the NAFSAN Robots app

iPhones can't talk to an HC-05 / HC-06; Apple only lets apps use Bluetooth LE. Fit an **HM-10** module instead
(see Wiring) and use the free **NAFSAN Robots** app (coming to the App Store and Google Play). It also works on
Android.

1. Switch the robot on. **Don't** pair the HM-10 in the phone's Bluetooth settings, because the app connects to
   it directly.
2. Open **NAFSAN Robots**. Pick **Walking Humanoid** as the robot and **Arduino** as the brain, then pick
   **HM-10** as the Bluetooth module.
3. Tap **CONNECT**, wait a few seconds and tap **HMSoft** (or **BT05**) in the list. The status turns green,
   and the HM-10's LED stops blinking.

The robot's controls are the same as in the Android app above.

## 10. Changing the design

```
cd CAD
pip install manifold3d numpy pillow
python humanoid_generator.py   # parts + pictures (CAD/build, Images)
python check_fit.py            # must end with "ALL CHECKS PASSED"
python bed_layouts.py          # print beds -> STL/
python design_sheet.py         # 2D design sheet -> Images/
python humanoid_wiring.py      # wiring diagram -> Images/
python assembly_guide.py       # step-by-step pictures -> Images/guide/ (a few minutes)
python animate.py              # 3D animation -> Images/humanoid_animation.mp4 (about 15 minutes, needs ffmpeg)
python build_guide_pdf.py      # this README -> "NAFSAN Humanoid R1 - Build Guide.pdf" (needs Chrome or Edge)
```

The motion code lives twice: in the Arduino sketch and in `CAD/firmware_sim.py`, a line-by-line
Python copy. The tests and the animation use the Python copy. `check_fit.py` checks that both have
the same tables, so change both together.

**What `check_fit.py` tests (112 checks, all passing, see `check_fit_report.txt`):**

- **Parts:** every printed part is one solid piece, and the right foot is the mirror of the left.
- **Servos:** each of the 6 servos fits its window, can actually be put in (the way the guide says),
  and its ear screws hit pilot holes in solid plastic.
- **Horns:** each horn fits its pocket and is locked against turning.
- **Screwdriver access:** every horn screw and every ear screw can be reached with a screwdriver, in
  the order of the guide.
- **Body:** the lid screws line up with the posts. The tray rests on the ledges and goes in from the
  top, and the lid pins hold it down. The HC-SR04 goes in and is held there.
- **Assembly:** nothing clashes in the assembled robot (servos, battery, buck, HC-05, board, plugs,
  switch, screws). This is tested with 3 expansion-board sizes: 60 × 56, 69 × 54 and 53 × 36 mm.
- **Motion:** each leg and arm moves through its whole firmware range without hitting the body.
  The two legs and feet never touch each other in any pose the firmware makes: all moves, all actions,
  all speeds, and switching between moves.
- **Standing and walking:** both soles are flat on the floor and nothing else touches it.
  The robot stands stable. Every move is run through the balance simulation for 6–14 s: it must go
  the right way and never fall over.

The balance simulation (`biped_sim.py`) is quasi-static: it is good for slow, shuffling biped walking, but
it ignores momentum and slipping. On a real floor the speed and turning rate will differ a little
from the simulation.

## 11. Troubleshooting

| Problem | Fix |
|---|---|
| Upload fails | Unplug the HC-05 TXD wire. Try the other Nano processor option. |
| Nano resets when it moves, servos twitch | The servos need the buck's 5 V (3 A+) and the capacitor. Check that all grounds are joined. Charge the cells. |
| No response from the app | HC-05 TXD → D0, RXD → D1 through the divider. Baud 9600. Its LED blinks slowly once connected. |
| A joint moves the wrong way | Run the servo test (`X`, section 8) and flip that joint's `DIR`. |
| Walks in a curve | Trim the hips (section 8) so both legs point straight forward in calibrate pose. |
| Falls over sideways, or the feet drag | Trim the ankles so both soles are flat. Use a lower speed. Add rubber strips to the soles. |
| Hardly moves on carpet | Small biped robots shuffle. Walk them on a hard, smooth floor. |
| The app can't find the HM-10 | Turn Bluetooth on, and on Android also allow "Nearby devices" (on older phones, Location). The module shows as **HMSoft**, **BT05** or **JDY-08**; don't pair it in Settings. Its LED blinks while waiting and stays on once connected. |

## Licence

© 2026 NAFSAN ROBOTICS. Everything here (3D designs, pictures, video, this guide and all the code) is
licensed **CC BY-NC-SA 4.0: non-commercial use only**. You may build, change and share it for personal,
school and club use if you credit NAFSAN ROBOTICS and share your changes the same way. Selling parts, kits,
robots or files, or using the code or designs commercially, needs written permission. See [LICENSE](LICENSE).

Arduino is a trademark of Arduino SA. NAFSAN ROBOTICS is not connected with or endorsed by Arduino. LEGO® is a trademark of the LEGO Group, which does not sponsor or endorse this project.
