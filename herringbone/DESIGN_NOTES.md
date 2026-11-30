# Herringbone wrist gearbox: design notes

The record of the J4 (wrist) gearbox: what it is now, why it is that way, what the prototype taught us, and what's still
open. Written by the "Radical Fucking Gearbox Designs" session, last updated 2026-11-29. Read this before changing the
gearbox. Read `report.txt` for the live numbers; it's rewritten on every build.

## Where everything is

| What | Where |
|---|---|
| Design script (the model) | `tools/herringbone_planetary.py` (CRLF line endings: edit with Edit or Python, never `sed -i`) |
| Run it | `python tools/herringbone_planetary.py` (~1.5 min). Writes everything below |
| Parts in their assembled place | `herringbone/step/*.step`, plus `assembly.step` (51 solids) |
| Parts in print orientation | `herringbone/print/*.step` |
| Checks, loads, hardware, assembly, print notes | `herringbone/report.txt` |
| Print plate 1: spider, input shaft, 3 planets, 4 head spacers | `herringbone/print/herringbone_plate.3mf`, from `tools/herringbone_plate_3mf.py` |
| Print plate 2: everything else | `herringbone/print/herringbone_plate_2.3mf`, from `tools/herringbone_rest_3mf.py` (written by Robot arm control and kinematics; reuses plate 1's script) |
| Prototype-only retainer plate | `herringbone/print/herringbone_retainer_0.74.3mf` (same retainer as on plate 2) |
| Thingiverse description (paste-ready) | `herringbone/THINGIVERSE.md` |
| Cura profile "herringbone" | `%APPDATA%\cura\5.14\quality_changes\creality_ender3pro_herringbone.inst.cfg` + `creality_base_extruder_0_%232_herringbone.inst.cfg` |
| Older snapshot (stale, from before the 624 planets) | `robo_chess/herringbone pre-scaled for print/` |
| Sizing history (other sessions' numbers) | side-session notes `herringbone_compound_numbers.md` |

After any rebuild, rerun both plate scripts: `python tools/herringbone_plate_3mf.py`, then
`python tools/herringbone_rest_3mf.py`.

**Cura profile values:** standard PLA, flow 90.9, initial layer 210 °C, print 205 °C, bed 50 °C, first layer speed 20,
infill 60, top/bottom 50, inner wall 40, outer wall 30, shrinkage 100% (Mike: leave it). It needs a Cura restart to show
up. It hasn't been checked in Cura.

## The design now

### Gears
- **Teeth:** module 1.5 normal, 20° pressure angle, 22° herringbone, 11 mm face. Sun 8, planets 3 x 13, ring 34, so
  **5.25:1** with the ring fixed and the carrier as the output.
- **Profile shift:** the sun is shifted +0.424 so 8 teeth don't undercut. The planets take −0.424, which keeps standard
  centres (planet circle r 16.987).
- **Ring tips:** 52.80. They can't be 52.0: at 52.0 they dig into the planet roots (the limit is 52.685).
- **Split ring:** the ring is split at the V (z 21.4) into half A (motor side) and half B. A herringbone ring can't be
  assembled in one piece.
- **Sun clearance:** 0.06 at the pitch circle (`--sun-backlash`), about 6 arcmin at the output. Mike prints six sun
  test pieces (`sun_test_000`..`150`) to choose it.
- **Ring clearance:** 0. The spider blades push each planet into the ring.

### Axial stack (z 0 = the motor plate's underside)

| z (mm) | Part |
|---|---|
| −45.2 .. −22.2 | motor (17HE08 pancake) |
| −22.2 .. −19.8 | nuts on the motor face |
| −1.4 .. 1.0 | nuts up in the plate's pockets |
| 0 .. 5.2 | motor plate; its register boss 5.2 .. 7.2 sits in half A's recess |
| 7.2 .. 14.2 | input 6808: outer ring on the plate boss, inner ring on the input shaft's disc |
| 15.9 .. 26.9 | sun and planets |
| 27.4 .. 37.4 | spider bosses + blades |
| 38.4 .. 41.4 | spider back disc |
| 42.4 .. 49.4 | output 6808 (seat now 42.0, see the prototype findings) |
| 49.4 .. 55.4 | retainer |
| 49.4 .. 59.2 | output disc; output face at 59.2 |

### Bearings and shafts
- **Input shaft:** the sun is solid on it. The shaft runs in the input 6808 (on the plate), and the sun's tip journal
  (10.0) runs in a 6800 in the spider. The motor's own bearings carry no gear load.
- **Output:** the spider runs in its own 6808 in half B. The output disc clamps that bearing's inner ring with 3 M3 x 10
  screws into the spider.
- **Seats:** shaft seats 39.9 in the 6808 inner rings; housing seats are 52.0 bores (light press, because his printer
  prints holes small).

### Planets (since 2026-11-25)
- **Bearing:** one 624 (4 x 13 x 5) dead centre in each planet, pressed in from the spider side onto a lip on the motor
  side. The 8.0 lip bore is also the screw head's pocket, so the motor-side teeth sit on a 4.0 rim.
- **Axle:** an M4 x 20 cap screw (24 overall). The head is inside the planet, on a printed 1.5 head spacer (4.3 x 6.0)
  that bears on the 624's inner ring. The screw threads up into the **spider** (the output). Mike corrected me there:
  "millimeter screws have to screw into the output shaft."
- **Spider side:** a 6.0 x 0.5 nose built into each spider boss bears on the 624's inner ring. Mike (option 2): "I don't
  want to take any strength away from those arms."
- **Screw holes:** M4 into 3.5 tap holes, 10.5 deep, with a 0.3 lead cone. Kept loose in PLA (Mike: not too tight).
- **Getting the screws in:** they go up through 3 slots in the input shaft's disc, before the input 6808 is pressed on.
  The 6808 then closes the slots.

### Spider (the planet carrier and output)
- **Spring blades:** one straight 1.60 x 10 PLA blade per planet, from the rim to the planet's boss. The bosses are
  printed 0.6 outside their running radius, so each planet is pushed into the ring with 8 N: no slop at the ring.
  Bending held at 26.4 MPa. Wind-up 1.3 arcmin per N·m at the output.
- **Prior art:** US 10,605,332 (blade springs pushing planets radially).
- **Why straight blades:** a spiral-arm version was rejected. Torque changed each planet's push by 42–53 N, so it would
  jam one way and let go the other.

### Motor coupling: dog bone (since 2026-11-25)
- **Layout:** a printed hub covers the whole 5 x 20 D-shaft, with an M3 x 6 grub on the flat in an M3 x 4 x 5 insert at
  z −10.7. The bone has a crowned (R 15) hex at each end, into sockets in the hub and in the input shaft's disc.
- **Sizes:** hex 12 across flats, neck 9, hub 20 OD, plate hole 24 (the hub lifts out through it).
  - Mike asked for the beefier size: "the root diameter of that coupling is ridiculously small."
- **Bone fit:** the bone is 12.08 across flats in 12.10 sockets. Mike printed it bigger and it fits; he said ".08",
  read as 0.08 mm. Modelled as a uniform scale of x1.0067.
  - Free turn: ±0.26° per end, so ±6 arcmin at the output.
  - Misalignment: runs free with the motor up to 0.4 off centre (2.9° tilt).
  - End gaps: 0.45 each end.
- **Stress at the 17HE08's pull-out (0.115 N·m):** 19 MPa contact, 0.8 MPa neck twist. Fine cold. PLA creeps when warm,
  so print the hub and bone in nylon or PETG.

### Motor mount (2026-11-27)
- **Gap:** the motor hangs 22.2 below the plate on its 4 M3 x 30 screws. The heads are in counterbores inside the plate,
  0.2 under the input 6808, and the screws go 3.8 into the motor. The gap lets air through (Mike's reason for the
  standoffs).
- **Nuts:** Mike swapped the PLA tubes for metal nuts: "the plastic standoff tubes are not going to be able to deal with
  the heat." In the model: one nut up in each 8.4 x 1.0 plate pocket and one on the motor face. The nuts are solids
  41–44 and 47–50.
- **Gauges:** the printed tubes (8 OD, 23.2 long) stay in the model and on plate 2 as gauges. Mike: "I need those tubes
  in the model anyway because I use them for standoffs when I adjust the nuts", and "after the distance is set, we just
  slide the spacers back out."
- **Plate-nut pressure:** each plate nut bears on 17 mm² of PLA, about 18 MPa when snugged. That creeps if the plate gets
  hot. An M3 washer under each nut halves it (suggested, not done).

### Housing and arm fit (drop-in where the old spread cycloid sat)
- **Body:** 70.5 OD with 12 lug-nut grooves (6 wide x 3 deep at 15 + 30k°, lips rounded 1.0), from Mike's photo. Every
  screw sits on a land.
- **Clamp:** 3 x M3 x 55 bolts, heads on the retainer (top at 58.4, 0.8 under the claw cup), through both ring halves
  (3.0 fit holes, which clock the two tooth halves) into M3 x 4 x 5 inserts in the plate's underside, on r 31.5 at
  0/120/240.
- **Arm mount:** link C's 6 x #4 x 3/4" wood screws go up through the plate into half A. They're on r 32.4 at 33.16 /
  90 / 146.84 / 213.16 / 270 / 326.84°, with D2.4 pilots to z 16.
- **Output:** 3 x M3 x 4 x 5 inserts on r 15 at 0/120/240, at z 59.2, same as the cycloid. The claw adapter bolts on
  unchanged.

### Strength (calculated, PLA, load share 1.3, dynamic 1.2)
- **Tooth forces per N·m at the output:** 12.8 N per mesh; bending sun 3.6, planet 4.2, ring 1.7 MPa.
- **Safe output:** teeth 4.8 N·m at 25 MPa (planet rim included); bearings 19.2 N·m at their static rating.
- **What the motors give at the output:**
  - 17HE08 pancake: 0.55 N·m at full current
  - 17HS19 (48 mm): 1.9 N·m moving, 2.8 holding. Neither can break it.

## Decision log (Mike's calls)
- **2026-11-23:** started from Mike's sketch, "best ratio we can get without sacrificing strength and teeth and slop in
  the gears". Single-stage 8/13/34. Compound and Wolfrom versions were sized and dropped (see the sizing notes).
  Rebuilt the same day as a drop-in for the cycloid's spot on the wrist.
- **2026-11-24:** motor plate pilot pocket 22.4 → 22.05. Later replaced by the coupling.
- **2026-11-25:**
  - motor on standoffs + dog-bone coupling; bone beefed up to 12 AF / neck 9
  - half A's register recess 0.5 deeper: support marks were holding the halves off the plate; it's now 2.52 deep
  - planets on one 624 + M4 x 20 each, lip moved to the motor side ("Move the lip")
- **2026-11-26:**
  - boss spacers built into the spider as noses; the spider prints collar end down
  - Cura profile, and the 3MF plates inside a 200 x 200 safe zone
  - README written
- **2026-11-27, after the first prototype:**
  - Mike: "the screw box seems to work really nice."
  - bearing-seat changes (see below)
  - bone 12.08
  - motor on nuts
  - Thingiverse description and tags

## What the prototype taught us (2026-11-27)
1. **Support stock at the bearing seats.** Mike: "the pockets for the bearings should have at least 0.4 added." On the
   plates, no bearing pocket prints over support. The stock is on the two ledges the 6808 inner rings stop on: the input
   shaft's shoulder (it prints disc down) and the spider's shoulder (it prints collar down). Done:
   - half B's output pocket 0.4 deeper (seat 42.4 → 42.0)
   - the spider's 6800 pocket 0.4 deeper, and the sun's tip journal 0.4 longer to match
   - the input shaft's shoulder 0.4 above the input 6808's inner ring (a gap, so stock there can't push the shaft)
   - left alone: the planets' 624 pockets. They print open side up and set each planet on the ring's V, so 0.4 deeper
     would pull the planets off it.
2. **The output 6808 stood 0.74 proud of half B.** Most likely stock on the spider's shoulder, with the planets holding
   the spider on the V. Fix (Mike's): a 52.0 x 0.74 recess in the retainer over the bearing's outer ring. The retainer
   now prints bolt-head face down, recess up. On a fresh print with clean seats, that outer ring is held only by its
   press fit (up to 0.74 under the retainer, 0.4 over the lip). The planets' V holds the output axially.
3. **The motor needed 1.2 A peak to turn the gearbox.**
   - At 0.7 A peak it stalled, so the gearbox's own drag was about 0.28–0.55 N·m at the output: 3–5x what the wrist
     needs (~0.1 N·m).
   - First suspect: the proud output bearing under the old flat retainer, pushing the spider and planets off the V. A
     herringbone wedges when that happens.
   - Test given: loosen the 3 long bolts a turn and try 0.7 A. **Not reported back yet.**
4. **The dog bone was sloppy:** 5 mm of swing at the 20 mm hub, about 29°. The drawn clearance only allows 0.4 mm there.
   Mike printed the bone 0.08 bigger and it fits; the model now matches.
5. **Motor heat.** On the bench TB6600 at 1.0 A (1.2 A peak) and 12 V, the 17HE08 ran blister hot. That's normal for a
   stepper at rated current (rated 1.0 A, 3.6 Ω, 17 N·cm), but PLA creeps from ~50 °C and softens at 55–60 °C. Keep
   the motor case under ~45 °C. The PLA standoffs became nuts (item 5 of the motor mount above).

## Electronics this gearbox will run on
- **Bench:** TB6600 on 12 V (current set by DIP switches: 0.5 A / 0.7 A peak is its lowest row).
- **The bot:** a 24 V supply and a BigTreeTech Octopus ("beech tree octopus" in Mike's dictation).
  - TMC drivers in UART mode, so current is set in firmware per joint and can change live: Klipper
    `SET_TMC_CURRENT STEPPER=... CURRENT=... HOLDCURRENT=...`, Marlin `M906`. Mike: "Then we can drop the current down on
    these motors and not worry about cooking them."
  - A TMC2209 tops out around 1.4 A. The 2 A 17HS19s on the chain drives may want TMC5160s.
- **Idle current:** the chain-drive joints back-drive (ball screws), so their idle current must still hold the arm.
  Mike: "It's going to be a matter of trial and error getting the current safe zone for idle." Offered: a Klipper macro
  that steps the hold current down 0.05 A at a time.
- **Fans:** a 40 mm 24 V fan on every motor later. Mount not designed yet: side or back; for the pancake, on the back
  with a heat sink and a thermal pad.

## Open items
- **Gauge tubes vs nuts:** a closed 23.2 tube can't sit on the screw with both nuts on, and can't come off sideways once
  the face nut is down. Asked Mike how he uses them; no answer yet. Options: a 3.2 slot down one side, a different
  length (18.4 between the two nuts), or a gauge that isn't on the screw. Step 8 of `THINGIVERSE.md` stays generic
  until then.
- **Drag test result:** see prototype finding 3. Then run the new retainer at 0.7 A.
- **Sun clearance:** which sun test piece fit best? The input shaft is still drawn at 0.06.
- **Washers under the plate nuts:** suggested.
- **Hub and bone in nylon or PETG:** suggested.
- **Thingiverse:** fill in layer height and infill; settle the gauge step; Mike to decide on a patent before posting
  (posting starts the US one-year clock and ends most foreign rights) and on a license (the README says all rights
  reserved).
- **Pry fix:** Mike declined it ("Not now").
- **Uncommitted:** everything since commit `3662e13`: the herringbone outputs, `README.md`, `THINGIVERSE.md` and these
  notes. Mike commits and pushes himself; the remote is `origin` on GitHub, and main was in sync at `e39b82d`.

## Rules for working on this gearbox
- **Solid order:** Robot arm control and kinematics reads `assembly.step` BY SOLID INDEX. Keep the order; add new solids
  at the end; tell that session the new indices. It owns the scene files (don't edit `scene.json` from here).
  - 0–9: printed parts (0 motor_plate, 1 half A, 2 half B, 3 retainer, 4 input shaft, 5–7 planets, 8 spider,
    9 output disc)
  - 10: motor (left out of the scene; a NEMA 17 stand-in replaces it)
  - 11–13: input 6808, output 6808, 6800
  - 14–22: 624 / M4 screw / head spacer per planet (16/19/22 = head spacers)
  - 23–38: clamp bolts and plate inserts, disc screws, motor screws (32–35), output-disc inserts
  - 39 motor hub, 40 dog bone
  - 41–44: plate nuts (were the standoff tubes)
  - 45 grub, 46 hub insert
  - 47–50: motor-face nuts
  - In the scene, "J4 herringbone (x −600)" lists the housing-side solids; the output entry lists the rest.
- **Fits:** press fits 0.025 at most. His printer prints holes small, so size fits in the part, not in Cura.
- **Strength before fit:** check stress against PLA (~60 MPa yield, ~25 MPa for fatigue and heat) for load-bearing parts.
- **Files:** STEP from us, not STL. No slicing unless a design question needs it.
- **Mike's words** come through dictation: "standoffs" can mean supports; "screw box" = gearbox; "pens" = pins.
