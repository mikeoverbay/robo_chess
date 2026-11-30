#!/usr/bin/env python3
"""
harmonic_plates_3mf.py - the harmonic drive's print plates for Cura (200 x 200 safe zone on his Ender), from
robo_chess/harmonic/print/*.step (run harmonic_drive.py first). Uses herringbone_plate_3mf.py's writer.

  harmonic_plate_pla.3mf    housing, output hub, wave generator, 4 head spacers + 1 spare
  harmonic_plate_nylon.3mf  flexspline (must be nylon: it flexes every turn), motor hub + dog bone (nylon takes the
                            motor's heat; skip them if the herringbone's are reused)

The motor plate, retainer, output disc and gap gauges are the herringbone's (same files, same prints).
    python harmonic_plates_3mf.py
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import herringbone_plate_3mf as P  # noqa: E402

PRINT = os.path.join(os.path.dirname(HERE), "harmonic", "print")
PLATES = {
    "harmonic_plate_pla.3mf": [
        ("housing.step", "housing (motor end down) - SUPPORT in the recess", -45.0, 15.0),
        ("output_hub.step", "output hub (collar end down)", 35.0, 45.0),
        ("wave_generator.step", "wave generator (cam down)", 35.0, -15.0),
    ] + [("spacer_head.step", f"head spacer {i + 1}", -70.0 + 12.0 * i, -50.0) for i in range(5)],
    "harmonic_plate_nylon.3mf": [
        ("flexspline.step", "flexspline - NYLON (cup bottom down)", -20.0, 0.0),
        ("motor_hub.step", "motor hub (bore end down)", 40.0, 15.0),
        ("dog_bone.step", "dog bone (on end)", 40.0, -20.0),
    ],
}

if __name__ == "__main__":
    P.PRINT = PRINT
    for fn, layout in PLATES.items():
        P.LAYOUT = layout
        P.OUT = os.path.join(PRINT, fn)
        P.main()
