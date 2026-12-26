# Two-finger claw (CadQuery)

`claw.py` builds the claw, checks it, and writes `out/`:

```powershell
& "$env:LOCALAPPDATA\Programs\Python\Python312\python.exe" cad\claw.py
```

Change a parameter at the top of `claw.py` and run it again.

## How it works

The MG90S hangs under the base plate with its shaft pointing up. Finger A is
pressed onto the servo's single-arm horn, so the servo turns it directly.
Finger A's gear meshes with finger B's gear, which turns on an M3 bolt, so the
fingers move as a mirrored pair. Gears: module 1.25, 18 teeth, 20°, 0.15 mm
backlash. The mount face (Y = 0) bolts to the wrist-roll servo's double-arm
horn.

The checks cover 29 positions from closed to fully open: no part clashes, and
the teeth stay in mesh (0.07 mm gap on each side). The jaws open from 1 mm to
62 mm. The claw is 82 mm long from the mount face.

## Files

| File | Print | Notes |
| --- | --- | --- |
| `claw_base` | upside down (plate top on the bed) | PLA+ |
| `finger_a`, `finger_b` | upside down (flat top on the bed), so finger A's horn pocket faces up | PLA+ |
| `claw_assembly.step` | not printed | import into Onshape; includes a rough MG90S for fit checks |

## Hardware

- MG90S servo (metal gears), 2 M2 self-tapping screws for its tabs
- Finger B pivot: M3 x 20 screw and M3 nut (nut trap under the plate)
- Horn screws: M2 x 8 for finger A's horn centre (it passes through the finger), plus the servo's own screws for the roll horn
- Rubber or TPU on the jaw faces: about doubles the grip on smooth objects

## Measure before printing (VERIFY in `claw.py`)

- MG90S body size, tab height (`SV_TAB_TOP`), shaft position (`SV_SHAFT_FROM_END`) and horn seat height (`HORN_SEAT`)
- Both horns: hub diameter and height, arm length and widths, arm thickness
- Wrist pitch axis to the wrist-roll horn face: the design says 55 mm. If the real one differs, change `WRIST_LINK` in `esphome/components/desk_arm/config.h` and `rollFace` in `sim/viewer.html`

## Grip strength

Each jaw pushes about 2.5 N at 4.8 V and 3.2 N at 6 V when the servo stalls.
A 100 g object needs about 1.2 N per jaw on bare PLA, or 0.6 N with rubber
pads. The gears don't lock, so the servo has to keep pushing to hold an object
and will run warm on long holds.
