# Harmonic drive (strain wave) wrist gearbox: design notes

A 31:1 harmonic drive that drops in where the herringbone sits on the wrist (J4). Started 2026-11-29 in the "Radical
Fucking Gearbox Designs" session. Read this before changing it; `report.txt` has the live numbers from each build.

## Where everything is

| What | Where |
|---|---|
| Design script | `tools/harmonic_drive.py` (imports `tools/herringbone_planetary.py` for the shared parts) |
| Run it | `python tools/harmonic_drive.py` (~2 min; `--no-checks` ~1 min; `--mesh-only` for the tooth check alone) |
| Parts in place + `assembly.step` | `harmonic/step/` |
| Parts in print orientation | `harmonic/print/` |
| Print plates | `harmonic/print/harmonic_plate_pla.3mf`, `harmonic_plate_nylon.3mf`, from `python tools/harmonic_plates_3mf.py` |
| Checks, loads, hardware, assembly, print notes | `harmonic/report.txt` |

**Shared with the herringbone (same files, same prints):** motor plate, retainer (52 x 0.74 recess), output disc, motor
hub, dog bone (12.08 across flats), gap gauges, M3 nuts. If one of those changes in `herringbone_planetary.py`, both
gearboxes change.

## How Mike chose it (2026-11-29)
- **The gearbox:** "harmonic drive".
- **The ratio:** "I want a gear ratio that will be able to 3d print". The limit is tooth size, not ratio: module 0.8 makes
  teeth 1.26 thick on the pitch line, 3 lines of his 0.4 nozzle (0.6 is the smallest worth trying, 0.5 too fine). Ratio
  = flexspline pitch diameter ÷ (2 x module), so it's set by size. The options were 31:1 in the 70.5 wrist body, 44:1 at
  ~90, 50:1 at ~100.
- **His pick:** "70.5 body, 31:1", then "Build it" (over printing a tooth-fit coupon first).
- **Defaults he didn't object to:** nylon flexspline, a wave generator on 4 of his 624s, the herringbone's motor side
  and output side reused.

## The design

### Teeth
- **Sizes:** module 0.8. The flexspline has 62 teeth (pitch d 49.6), the circular spline 64 (pitch d 51.2). With the
  circular spline fixed and the flexspline as the output, the ratio is **31:1**, and the output turns against the input.
- **Pressure angle 30°.** Flexspline teeth 0.56 addendum + 0.72 dedendum (1.28 tall), tip land 0.60. Circular spline
  0.56 + 0.88 (1.44 deep, with deeper roots for the cup's lean). Spline spaces 0.10 wider than the teeth.
- **Push:** the flexspline is pushed **0.72** (0.9 module) out on its long axis.
- **How the teeth were chosen:** a 2D mesh check moves every flexspline tooth as a rigid body with the flexing rim
  (inextensible neutral line, w = w0 cos 2u, v = −w0/2 sin 2u, section turning (v − w′)/RN) through 8 wave-generator
  positions over one spline pitch. It runs at three heights: open end, middle and inner end of the face. The cup bottom
  is taken as rigid, so the open end over-pushes by 17% and the inner end under-pushes by 17%: the worst case.
  - 20° interfered everywhere.
  - 25° interfered at both ends.
  - 30° with push 0.9 m and spaces 0.10 wider is clean at all three heights: smallest gaps 0.019 / 0.072 / 0.028.
- **Backlash as drawn:** ±11.6 arcmin at the output, the worst-case figure. His printer prints holes (the spaces) small,
  so the printed drive should have less. `S_EXTRA` is the one number to tune after the first print.
- **Load sharing:** once the backlash is taken up, 26 of the 62 teeth are within 0.05 mm of touching.

### Flexspline (nylon)
- **Cup:** teeth at the open (motor) end, z 10–18. The wall is 1.2 under the teeth; root d 48.16, bore d 45.76. The cup
  is 24 long from the teeth to its bottom (z 38).
- **Cup bottom:** a 1.2 flexing ring from r 18 to the wall, then a 2.0 bolted centre with a 25 hole for the hub's boss.
  6 x M3 x 8 screws at r 15.5, heads inside the cup, go up into the output hub's flange. There's a 1.5 fillet inside the
  bottom corner and a 0.5 lead-in at the mouth for the rollers.
- **Stress:** rim bending 5.3 MPa, cup wall 3.8 MPa. Nylon's fatigue limit is ~20 MPa. In PLA the rim would see ~11 MPa
  and crack over time, so **nylon only**.
- **Force to hold it oval:** ~2 N per lobe.
- **Assembly needs the oval:** round, the flexspline's tooth tips (r 25.36) sit outside the spline's tips (r 25.04), so it
  only goes into the circular spline with the wave generator already inside it.

### Wave generator (PLA, printed in one piece)
- **Layout:** a cam plate (r 21.2, z 7.4–11.0) plus the socket hub for the dog bone (same 12.10 hex as the herringbone's
  input shaft, socket z 7.4–14.2, 2.0 roof). The shaft is d 12 up to z 33, then a d 10 tip in the 6800 inside the output
  hub's boss.
- **Rollers:** 4 x 624, two per lobe at ±25° from the long axis, centres r 16.865. They sit on 6.0 x 0.5 noses on M4 x 10
  screws, with 1.5 printed head spacers under the heads, cut into 3.5 holes with a 0.5 floor left under them. The centre
  radius comes from a 4-load ring model (modes 2–10), so the long axis gets the full 0.72.
- **Clearances:** the cam's underside clears the motor screw heads by 0.4 and the plate boss by 0.2. The cam clears the
  flexspline's short axis by 0.84 at the open end.

### Output hub (PLA)
- **Layout:** boss d 24 (z 33–39.2, holds the 6800), flange d 36 that the cup bottom screws to, shoulder 42 and collar
  39.9 in the output 6808. Same as the herringbone's spider from z 41.4 up, so the output 6808, retainer and output disc
  are unchanged.

### Housing (PLA, one piece, z 5.2–49.4)
- **Bottom to top:** register recess over the plate boss (2.52 deep, as half A's), then the circular spline (64 internal
  teeth from the recess up to z 18.5), then a 52 bore for the cup, then a 45° step in to the lip, then the output 6808
  pocket (0.4 deeper, Mike's support-stock rule).
- **Why the spline starts at the recess:** the flexspline slides in from the motor end through the spline's spaces.
- **Outside:** the same grooved 70.5 body, arm screw pilots and clamp-bolt holes as the herringbone. Walls: spline root to
  the arm pilots 4.7, bore to the bolt holes 4.

### Strength and speed (calculated)
- **Teeth:** 40 N at the teeth per N·m out. With 6 teeth carrying, 2.3 MPa per N·m, so ~6 N·m safe at 15 MPa in nylon.
- **With the 17HE08 pancake:** 1.8–2.5 N·m out (printed strain-wave drives run ~50–70%). The herringbone gave 0.55, so the
  motor can run at a much lower current and stay cool.
- **Speed:** 31:1, so at 250 rpm the wrist turns 48°/s (the herringbone 286°/s); 600 rpm gives 116°/s. Robot arm control
  and kinematics will need this before it goes on the arm.
- **Not calculable:** the torque where the flexspline starts jumping teeth (ratcheting). Measure it on the bench.

## Assembly (short form; full list in report.txt)
1. Inserts in.
2. 6800 into the hub's boss.
3. Flexspline onto the hub (6 x M3 x 8 from inside the cup).
4. Rollers onto the cam (M4 x 10 + spacers), then push the wave generator into the cup, tip into the 6800.
5. That unit into the housing from the motor end, turning until the lobes' teeth slide into the spline. Then the output
   6808, the output disc and the retainer.
6. Motor side as the herringbone: plate, nuts, gauges, motor, hub and grub, dog bone, plate on, 3 long bolts.

## Print
- **Housing:** motor end down; support only in the register recess.
- **Flexspline:** NYLON, cup bottom down.
- **Output hub:** collar end down.
- **Wave generator:** cam down.
- **Head spacers:** 4 + 1 spare, flat.
- **Plates:** the PLA plate has the housing, hub, wave generator and spacers. The nylon plate has the flexspline, plus the
  motor hub and dog bone (nylon takes the motor's heat; skip them if the herringbone's are reused).

## assembly.step solid order
- **0–8, the parts:** motor_plate, housing, flexspline (drawn bent oval, long axis on +x), output_hub, wave_generator,
  output_disc, retainer, motor_hub, dog_bone.
- **Then the bought parts in the script's order:**
  - motor, output 6808, 6800
  - 4 x (624, M4 screw, head spacer)
  - 6 flexspline screws
  - 3 x (clamp bolt, plate insert)
  - 3 disc screws, 3 disc inserts
  - 4 x (motor screw, plate nut, face nut)
  - grub, hub insert
- Not in any studio scene yet.

## Open items
- **First print:** check the tooth fit (wave generator in the cup, then into the housing). Measure backlash and the
  ratcheting torque.
- **Spline clearance:** tune `S_EXTRA` and `W0` to what the print shows.
- **Bought parts:** the 4 rollers are 624s; Mike has some from the herringbone's planets (how many spare is unknown). The
  M4 x 10s may need buying.
- **On the arm:** tell Robot arm control and kinematics the solid order and the 31:1 speed change.
- **Built in the same day it was asked for:** nothing about it has been printed or tested yet.
