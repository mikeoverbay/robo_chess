# Link shells: design notes

Snap-on 2 mm outer shells for the arm's three chain-drive links. Asked for 2026-11-30, built the same day by the
"Radical Fucking Gearbox Designs" session. `report.txt` has the live numbers from each build.

## Where everything is

| What | Where |
|---|---|
| Script | `tools/link_shell.py` (~3 min with checks; `--no-checks` ~10 s with `--cache`) |
| Shells in the straight arm (design frame) | `link_shell/step/link_{A,B,C}_shell.step` |
| Shells in the studio frame (ride with J1 / J2 / J3 like the link files) | `link_shell/studio/link_{A,B,C}_shell.step` |
| Print files, one half per plate, already turned on the bed | `link_shell/print/link_{A,B,C}_shell_{py,my}.step` and `.3mf` |

The script reads the links from the gearbox studio's `chain_drive_J1c_link_A`, `J2_link_B` and `J3_link_C` files, plus
the swivel yoke, the J4 herringbone, the J4 motor and the claw. It changes none of them. If the gearbox session changes
a link's walls, tabs, cheeks or window, rerun it.

## Mike's ask
"cover this thing with an external shell ... a couple of millimeters ... snap on using the holes at the joints and the
rectangular openings for the chain adjustment. Two pieces, one for each side, rounded off ... rectangular, tubular
shape ... so not only bolts are so visible." He had me build it as a new file and do all three links.

## The design
- **Two halves per link,** split on the centre plane, 0.2 short of it each side.
- **The tube:**
  - Side panel at |y| 45.5..47.5. The cheeks, collars and C's walls reach 45.0.
  - The top and bottom turn in round R8 corners (inside R6) and close into a rounded rectangular tube.
  - Inside it is 53.2 up from the joint line; the cover tabs reach 52.5.
  - Inside it is 13.2 down, and 29.3 down under the deep floor by the inner joint. The floor tabs reach 12.5 and the
    deep floor 28.8.
- **Knuckle (A, B):**
  - An R40 round over the next joint's cheek. R40, not R36, so the inside R6 corner clears the cheek disc's edge.
  - A split peg (D15.9, 4 fingers, D16.4 bump) pushes into the cheek's D16 bore: "the hole at the joint".
- **Knuckle (C):**
  - An R39 round over the J4 wrist.
  - +y half: a 43.4 square hole for the J4 motor, which stays in the air.
  - -y half: a D51.8 ring into the wall's D52.1 hole.
- **Window snaps:**
  - Three hooks catch behind the window's top edge: 1.6 x 8, 0.8 catch, 45 deg catch face so they pull off again.
  - Two plain tabs sit on its bottom edge. The chain's lower run is only 1.7 behind the wall there, so there is no
    room for a barb.
- **Near the joints:**
  - Only the panel and a lip down to |y| 43.2 continue past the end of the tube.
  - Every edge is cut back where the neighbour link, its shell, the yoke or the claw sweeps over the full joint range,
    plus 1.5.
- **Motors** stay outside (an opening over each one): they run hot, and fans go on later.

## Checks (2026-11-30 build)
- **Each half against its own link:** the only contacts are the intended ones.
  - Peg in the cheek bore: 0.02.
  - Hooks at the window edge: 0.22..0.26.
  - C's ring in the D52 hole: 0.09.
  - Everything else is 0.5 or more away.
- **Swept over each joint's full range** (1 deg steps, shells against the neighbour's parts and shells):

| Joint | Range | Closest | Between |
|---|---|---|---|
| J1 | 2.5..147.3 | 2.5 | A's shell and the yoke fork |
| J2 | -104..4.6 | 1.0 | B's deep cover screw heads under A's knuckle lip |
| J3 | -104..4.6 | 1.0 | C's deep cover screw heads under B's knuckle lip |
| J4 | 9..171 | 2.0 | C's shell and the claw adapter |

- **Not checked:** A against C at full folds, or the Bowden tube.

## Print
- **Each half on its own plate,** panel down. It is ~232 long, so the files are turned 34..56 deg on the bed:
  - A: 182 x 182.
  - B and C: 190 x 190.
  - All inside the 200 x 200 safe zone.
- **Settings:** PLA, 0.2 layers, no supports, 59..69 g each (~390 g for all six).
- **Bed-side edges:** the R8 edges overhang past 45 deg for their first ~2 mm. Turn on Cura's "Make Overhang
  Printable", or accept a soft bottom edge.

## Open
- Not printed yet: the hook fit, the peg grip and the bed-side edge are untested.
- Not in any studio scene (studio files ready in `link_shell/studio/`).
