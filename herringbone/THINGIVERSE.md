# 5.25:1 Herringbone Planetary Gearbox for NEMA 17

A printed herringbone planetary gearbox for a NEMA 17 stepper. It was designed as the wrist joint of the Robo Chess
robot arm, a robot that plays chess on a real board, and it works as a stand-alone gearbox too. Every printed part is
PLA. The bought parts are standard bearings, screws, nuts and heat-set inserts.

## Summary

### How it works

- **Gear train:** an 8-tooth sun drives three 13-tooth planets inside a 34-tooth ring. The ring is fixed and the
  planet carrier (the "spider") is the output, so the ratio is **5.25:1**.
- **Herringbone teeth:** every gear has a V-shaped double helix (22°). The two halves cancel each other's end thrust,
  so the gears run smoothly and quietly, and the V keeps the planets centred along their axis. The ring is split in two
  halves at the point of the V. That is the only way a herringbone ring can be assembled.
- **No slop at the ring:** each planet sits on a boss at the end of a springy blade in the spider. The bosses are
  printed 0.6 mm outside their running position, so once assembled each blade pushes its planet out into the ring with
  about 8 N. The planets mesh with the ring with no free play.
- **Planets on bearings:** each planet runs on a 624 ball bearing, on an M4 x 20 cap screw that threads into the
  spider. The screw head sits inside the planet.
- **Shafts on their own bearings:** the input shaft (with the sun on it) runs in its own 6808, and the sun's tip runs
  in a 6800 inside the spider. The output (spider) runs in a second 6808. The motor's own bearings carry no gear load.
- **Dog-bone coupling:** the motor drives the input shaft through a printed "dog bone", a short link with a crowned
  (ball-end) hex at each end. One end sits in a printed hub that covers the whole motor shaft, and the other end sits in
  a hex socket in the input shaft. The bone rocks a little in both sockets, so motor misalignment (up to about 0.4 mm
  off centre) never loads the bearings. The hub and bone are the cheap parts to replace.
- **Air-cooled motor mount:** the motor hangs 22.2 mm below the gearbox on its four screws and M3 nuts, so air flows
  between the motor and the plate. Four printed tubes set that distance during assembly, then come out. Printed plastic
  must not stay in contact with a hot motor.

### Specifications

| | |
|---|---|
| Ratio | 5.25:1 (sun 8, planets 3 x 13, ring 34) |
| Teeth | module 1.5 (normal), 20° pressure angle, 22° herringbone, 11 mm face width |
| Body | 70.5 mm diameter, 59.2 mm from the plate's underside to the output face (motor below that) |
| Output | 3 x M3 heat-set inserts on a 30 mm circle |
| Gear backlash (as designed) | sun mesh about 6 arcmin; coupling about ±6 arcmin; ring mesh 0 (spring-loaded) |
| Tooth strength (calculated, PLA) | about 4.8 N·m at the output before the teeth reach 25 MPa |
| With a NEMA 17 pancake (17HE08) | about 0.55 N·m out at full current |
| With a 48 mm NEMA 17 (17HS19) | about 1.9 N·m out while moving |

The strength and torque figures are calculated, not measured.

## Print Settings

- **Printer:** Creality Ender-3 Pro
- **Material:** PLA. Print the motor hub and the dog bone in **nylon or PETG** if you can: they touch the motor shaft,
  and PLA softens at about 55-60 °C. A stepper at full current runs hotter than that.
- **Supports:** spider (required), and the register recess on ring half A's motor end. No other part needs support.
- **Resolution / infill:** [fill in]

### Orientation

The STEP files in `print/` and the two 3MF plates are already in print orientation:

| Part | Face on the bed |
|---|---|
| Motor plate | motor side |
| Ring half A | motor end |
| Ring half B | V end (where the two halves meet) |
| Retainer | bolt-head face (the recess faces up) |
| Output disc | outer face (insert holes on the bed) |
| Input shaft | disc end |
| Planets (3) | motor face (bearing pocket up) |
| Spider | output face (collar end); boss noses point up |
| Motor hub | bore end (socket up) |
| Dog bone | standing on end |
| Gap gauges (4) | standing |
| Head spacers (3 + 1 spare) | flat |

**Spider:** it needs support under the back disc's rim and in the 1 mm gap under the blades and bosses. Clear **all**
of the support out of that gap, or the blades can't flex.

### Fits

The fits are sized for the printer they were made on, which prints holes slightly small. Bearing seats are light press
fits. Before printing everything, check your printer:

- **Sun test pieces** (`sun_test_000` ... `sun_test_150`): the sun alone at six mesh clearances, 0.00 to 0.15 mm.
  Try each in a planet and pick the one that turns freely without play. (The input shaft is drawn at 0.06.)
- **Dog bone in its sockets:** it should slide in without rattling. The bone is drawn 12.08 mm across the flats for
  12.10 mm sockets. If it rattles, scale the bone up slightly. If it binds, scale it down.
- **Bearing seats:** the bearing seats have 0.4 mm of extra depth for support marks. The retainer has a 0.74 mm recess
  over the output bearing for the same reason.

## Post-Printing

### Bill of materials

**Bearings**
- 2 x 6808-2RS (40 x 52 x 7): input shaft and output
- 1 x 6800 (10 x 19 x 5): sun tip, in the spider
- 3 x 624 (4 x 13 x 5): one in each planet

**Screws and nuts**
- 3 x M4 x 20 socket cap screws: planet axles (they cut their own thread in the spider)
- 3 x M3 x 55 socket cap screws, partly threaded: clamp the gearbox together, from the retainer into the plate
- 4 x M3 x 30 socket cap screws: motor
- 8 x M3 hex nuts: motor mount (one in each plate pocket, one on the motor face). Optional: 4 x M3 washers under the
  plate nuts.
- 3 x M3 x 10 socket cap screws: output disc to spider
- 1 x M3 x 6 grub screw: motor hub, on the shaft's flat

**Heat-set inserts**
- 7 x M3 x 4 x 5 (4.2 mm hole): 3 in the plate's underside, 3 in the output disc, 1 in the motor hub

**Motor**
- NEMA 17 with a 5 mm D-shaft 20 mm long. The D-flat must start no more than 9.5 mm from the motor face. Designed
  around the StepperOnline 17HE08-1004S pancake (23 mm body). A longer shaft won't fit the hub as drawn.

**Printed parts**
- Motor plate, ring half A, ring half B, retainer, input shaft (with the sun), 3 planets, spider, output disc
- Motor hub, dog bone
- 3 head spacers (+1 spare), 4 gap gauges
- Optional: the 6 sun test pieces

**Tools:** 3 mm hex key (M4 screws), 2.5 mm hex key (M3 screws), 1.5 mm hex key (grub), soldering iron for the
inserts.

### Assembly

1. **Inserts:** press the heat-set inserts in: 3 into the plate's underside, 3 into the output disc's outer face, 1
   into the motor hub's side.
2. **Planets:** press a 624 into each planet from the spider side, down onto its lip.
3. **Output:** slide the spider into ring half B from the V end. Press the output 6808 onto the spider's collar from
   the far end. Screw the output disc on with the 3 M3 x 10 screws (it clamps the bearing's inner ring). Put the
   retainer on half B's end.
4. **Planet cluster:** mesh the three planets around the input shaft's sun. Leave the input 6808 off for now.
5. **Into the ring:** push the cluster straight into half B, with each planet over its boss nose on the spider. The
   planets spin as the herringbone teeth go in. Turn the input shaft so its 3 slots sit under the planets.
6. **Planet screws:** through each slot, put a head spacer on an M4 x 20 and drive it up through the planet's 624 into
   the boss nose. As the screw starts its thread, it pulls the boss in the 0.6 mm that loads the blade. Snug only.
7. **Input bearing:** press the input 6808 onto the input shaft's disc. It closes the slots. Slide ring half A over the
   planets from the motor side, turning it so the teeth go in, and seat the 6808 in it.
8. **Motor:** push the hub onto the motor shaft and tighten the grub on the flat. Put the 4 M3 x 30 screws down
   through the motor plate (heads inside). Hang the motor on them with its face **22.2 mm below the plate's underside**,
   set with the printed gap gauges, and lock it with the nuts: one up in each plate pocket, one on the motor face.
   Then remove the gauges.
9. **Close it up:** drop the dog bone into the hub. Set the plate on the gearbox, turning the output a little until
   the bone's top end drops into the input shaft's socket. Run the 3 M3 x 55 bolts down from the retainer into the
   plate's inserts.

### Service

To replace the hub or the bone: take out the 3 long bolts and lift the gearbox off the plate. The bone pulls out.
Loosen the grub (from the side, between the motor screws) and the hub lifts off the shaft through the plate's 24 mm
hole. The motor stays on the plate.

### Notes

- **Motor heat:** keep the motor case under about 45 °C, either with a lower driver current or a fan. The plate around
  the motor nuts is PLA.
- **Driver current:** this gearbox needs much less torque from the motor than a direct drive. Turn the current down
  until it still runs reliably. That saves heat and protects the printed parts.

Designed by mikeoverbay.
