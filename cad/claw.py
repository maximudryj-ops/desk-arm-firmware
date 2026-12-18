"""Two-finger claw for the desk arm, in CadQuery.

The servo turns finger A directly. Finger A's gear meshes with finger B's
gear, so the two fingers swing open and shut as a mirrored pair.

Frame (mm):
  X  opening direction (finger A on -X, finger B on +X)
  Y  along the arm: the mount face that bolts to the wrist-roll horn is Y = 0,
     the fingers point toward +Y
  Z  plate normal: gears and fingers on top, gripper servo hangs underneath
The wrist-roll axis runs along +Y through X = 0, Z = ROLL_Z.

    python claw.py           build, run the checks, export to out/
    python claw.py --quick   build and export, skip the slow checks

Every value marked VERIFY is a guess until measured on the real part.
"""
import math
import os
import sys

import cadquery as cq

# ---------------------------------------------------------------------------
# Parameters
# ---------------------------------------------------------------------------
# Gears: two identical spur gears, 1:1.
M = 1.25            # module. 1.25 prints cleanly with a 0.4 mm nozzle
Z_T = 18            # teeth. 17+ avoids undercut at 20 degrees
PA = 20.0           # pressure angle, degrees
BACKLASH = 0.15     # total backlash, split between the two gears
GEAR_T = 7.0        # thickness of gears and finger arms

# Layout
CD = M * Z_T        # centre distance (22.5)
PX = CD / 2         # pivots at X = -PX (finger A, on the servo) and +PX (finger B)
PIVOT_Y = 32.0
PLATE_T = 4.0
PLATE_W = 50.0
PLATE_L = 46.0
ROLL_Z = -2.0       # wrist-roll axis height (near the claw's centre of mass)

# Gripper servo: MG90S (same body as the SG90). VERIFY all with calipers.
SV_L, SV_W = 22.8, 12.2     # body footprint
SV_H = 22.7                 # body height, bottom to top face (without the output dome)
SV_TAB_TOP = 18.4           # body bottom to the top of the mounting tabs
SV_TAB_SPAN = 32.5          # tab tip to tab tip
SV_TAB_HOLES = 27.8         # tab hole spacing
SV_SHAFT_FROM_END = 6.0     # output shaft centre to the near end of the body
HORN_SEAT = 1.0             # body top face to where the horn hub sits on the spline
CLEAR = 0.3                 # clearance per side for pockets

# Single-arm servo horn pressed into finger A from below. VERIFY.
HORN_HUB_D, HORN_HUB_H = 7.0, 4.0
HORN_ARM_LEN = 17.0         # shaft centre to arm tip
HORN_ARM_W0, HORN_ARM_W1 = 5.6, 4.0   # arm width at the hub and at the tip
HORN_FIT = 0.2              # extra clearance around the horn

# Fingers
CLOSED_GAP = 1.0            # gap between the jaw faces when fully closed
PAD_W, PAD_L = 8.0, 16.0    # jaw pad width (X) and length (Y)
PAD_DROP = 6.0              # pads reach this far below the gears: taller grip face
OPEN_DEG = 35.0             # finger rotation from closed to fully open

# Fasteners
M3_HOLE, M3_NUT_AF, M3_NUT_T = 3.3, 5.7, 2.6
BOSS_D, BOSS_H = 10.0, 7.0

# ---------------------------------------------------------------------------
# Derived heights
# ---------------------------------------------------------------------------
SERVO_TOP = SV_H - SV_TAB_TOP          # servo tabs screw to the plate underside (Z = 0)
GEAR_Z0 = SERVO_TOP + HORN_SEAT        # finger A's underside sits on the horn hub
GEAR_Z1 = GEAR_Z0 + GEAR_T
BODY_FRONT_Y = PIVOT_Y + SV_SHAFT_FROM_END
BODY_MID_Y = BODY_FRONT_Y - SV_L / 2
PAD_Y0 = PIVOT_Y + 34.0
PAD_Y1 = PAD_Y0 + PAD_L
PAD_X = -(CLOSED_GAP / 2 + PAD_W / 2)  # finger A pad centre (X)

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")


# ---------------------------------------------------------------------------
# Geometry helpers
# ---------------------------------------------------------------------------
def inv(a):
    return math.tan(a) - a


def gear_profile(m=M, z=Z_T, pa=PA, backlash=BACKLASH, n=12):
    """Involute spur gear outline, centred on the origin, one tooth on +X."""
    a = math.radians(pa)
    rp = m * z / 2
    rb = rp * math.cos(a)
    ra = rp + m
    rf = rp - 1.25 * m
    half_p = (math.pi * m / 2 - backlash / 2) / (2 * rp)  # angular half-thickness at pitch

    def half(r):  # angular half-thickness of the tooth at radius r >= rb
        return half_p + inv(a) - inv(math.acos(min(1.0, rb / r)))

    r0 = max(rb, rf)
    radii = [r0 + (ra - r0) * i / n for i in range(n + 1)]
    pts = []
    for k in range(z):
        c = 2 * math.pi * k / z
        tooth = []
        if rf < rb:  # radial flank from root circle up to the base circle
            tooth.append((rf, c - half(rb)))
        tooth += [(r, c - half(r)) for r in radii]
        tooth += [(r, c + half(r)) for r in reversed(radii)]
        if rf < rb:
            tooth.append((rf, c + half(rb)))
        pts += [(r * math.cos(t), r * math.sin(t)) for r, t in tooth]
    return pts


def gear_solid(z0, thickness, rotate_deg=0.0):
    g = cq.Workplane("XY").polyline(gear_profile()).close().extrude(thickness)
    g = g.val().rotate((0, 0, 0), (0, 0, 1), rotate_deg)
    return g.translate((0, 0, z0))


def bar(p1, p2, width, z0, z1):
    """Straight bar with round ends centred on p1 and p2."""
    (x1, y1), (x2, y2) = p1, p2
    length = math.hypot(x2 - x1, y2 - y1)
    ang = math.degrees(math.atan2(y2 - y1, x2 - x1))
    return (cq.Workplane("XY").workplane(offset=z0)
            .center((x1 + x2) / 2, (y1 + y2) / 2)
            .slot2D(length + width, width, ang).extrude(z1 - z0).val())


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).val().translate((x0, y0, z0))


def cyl(x, y, d, z0, z1):
    return cq.Workplane("XY").workplane(offset=z0).center(x, y).circle(d / 2).extrude(z1 - z0).val()


def fuse(*shapes):
    out = shapes[0]
    for s in shapes[1:]:
        out = out.fuse(s)
    return out.clean()


# ---------------------------------------------------------------------------
# Parts
# ---------------------------------------------------------------------------
P_A = (-PX, PIVOT_Y)
ARM_KNEE = (-PX - 4.0, PIVOT_Y + 20.0)
ARM_END = (PAD_X, PAD_Y0 + 2.0)
ARM_ANGLE = math.degrees(math.atan2(ARM_KNEE[1] - P_A[1], ARM_KNEE[0] - P_A[0]))


def arm_and_pad_a():
    return fuse(
        bar(P_A, ARM_KNEE, 10.0, GEAR_Z0, GEAR_Z1),
        bar(ARM_KNEE, ARM_END, 8.0, GEAR_Z0, GEAR_Z1),
        box(PAD_X - PAD_W / 2, PAD_X + PAD_W / 2, PAD_Y0, PAD_Y1, GEAR_Z0 - PAD_DROP, GEAR_Z1),
    )


def horn_cut():
    """Pocket for the single-arm horn, open from below, arm along finger A's arm."""
    w0, w1, L = HORN_ARM_W0 + 2 * HORN_FIT, HORN_ARM_W1 + 2 * HORN_FIT, HORN_ARM_LEN + HORN_FIT
    depth = HORN_HUB_H + HORN_FIT
    arm = (cq.Workplane("XY").polyline([(0, -w0 / 2), (L, -w1 / 2), (L, w1 / 2), (0, w0 / 2)]).close()
           .extrude(depth).val())
    hub = cq.Workplane("XY").circle(HORN_HUB_D / 2 + HORN_FIT).extrude(depth).val()
    cut = hub.fuse(arm).rotate((0, 0, 0), (0, 0, 1), ARM_ANGLE)
    # horn centre screw (M2 x 8) through the top, and two pilot holes for small screws
    screw = cq.Workplane("XY").circle(1.1).extrude(GEAR_T + 1).val()
    head = cq.Workplane("XY").workplane(offset=GEAR_T - 1.5).circle(2.4).extrude(2).val()
    pilots = [cq.Workplane("XY").center(r, 0).circle(0.75).extrude(GEAR_T + 1).val()
              .rotate((0, 0, 0), (0, 0, 1), ARM_ANGLE) for r in (9.0, 13.0)]
    cut = fuse(cut, screw, head, *pilots)
    return cut.translate((P_A[0], P_A[1], GEAR_Z0 - 0.01))


def finger_a():
    gear = gear_solid(GEAR_Z0, GEAR_T).translate((P_A[0], P_A[1], 0))
    return fuse(gear, arm_and_pad_a()).cut(horn_cut()).clean()


def finger_b():
    # Mirror image of finger A, but its gear is turned half a tooth so the
    # teeth interleave with finger A's.
    arm = arm_and_pad_a().mirror("YZ")
    gear = gear_solid(GEAR_Z0, GEAR_T, rotate_deg=180.0 / Z_T).translate((PX, PIVOT_Y, 0))
    collar = cyl(PX, PIVOT_Y, 8.0, PLATE_T + 0.3, GEAR_Z0 + 0.01)
    bolt = cyl(PX, PIVOT_Y, M3_HOLE, PLATE_T, GEAR_Z1 + 1)
    return fuse(gear, arm, collar).cut(bolt).clean()


def base():
    plate = (cq.Workplane("XY").box(PLATE_W, PLATE_L, PLATE_T, centered=(True, False, False))
             .edges("|Z").fillet(3.0).val())
    block = box(-20, 20, 0, 8, -14, PLATE_T)
    boss = cyl(PX, PIVOT_Y, BOSS_D, -BOSS_H, 0.01)
    body = fuse(plate, block, boss)

    cuts = [
        # servo body passes up through the plate
        box(-PX - SV_W / 2 - CLEAR, -PX + SV_W / 2 + CLEAR,
            BODY_MID_Y - SV_L / 2 - CLEAR, BODY_MID_Y + SV_L / 2 + CLEAR, -1, PLATE_T + 1),
        # servo tab screws (M2 self-tapping)
        *[cyl(-PX, BODY_MID_Y + s * SV_TAB_HOLES / 2, 1.8, -1, PLATE_T + 1) for s in (-1, 1)],
        # finger B pivot bolt (M3 x 20) and nut trap
        cyl(PX, PIVOT_Y, M3_HOLE, -BOSS_H - 1, PLATE_T + 1),
        cq.Workplane("XY").workplane(offset=-BOSS_H - 0.01).center(PX, PIVOT_Y)
          .polygon(6, M3_NUT_AF / math.cos(math.pi / 6)).extrude(M3_NUT_T + 0.01).val(),
    ]
    # Mount face (Y = 0): pocket for the wrist-roll servo's double-arm horn,
    # centre screw with driver access from the front, pilot holes. VERIFY horn.
    horn_t = 1.6 + HORN_FIT
    pocket = (cq.Workplane("XZ").center(0, ROLL_Z).circle(HORN_HUB_D / 2 + HORN_FIT).extrude(-horn_t).val()
              .fuse(cq.Workplane("XZ").center(0, ROLL_Z).rect(2 * (HORN_ARM_LEN + HORN_FIT), HORN_ARM_W0 + 2 * HORN_FIT)
                    .extrude(-horn_t).val()))
    cuts.append(pocket)
    cuts.append(cq.Workplane("XZ").center(0, ROLL_Z).circle(1.2).extrude(-9).val())
    cuts.append(cq.Workplane("XZ").workplane(offset=-horn_t).center(0, ROLL_Z).circle(2.9).extrude(-9).val())
    for x in (-13, -9, 9, 13):
        cuts.append(cq.Workplane("XZ").center(x, ROLL_Z).circle(0.75).extrude(-6).val())
    for c in cuts:
        body = body.cut(c)
    return body.clean()


def servo_dummy():
    """Rough MG90S with horn, for clash checks and the assembly view only."""
    b = box(-PX - SV_W / 2, -PX + SV_W / 2, BODY_FRONT_Y - SV_L, BODY_FRONT_Y, SERVO_TOP - SV_H, SERVO_TOP)
    tabs = box(-PX - SV_W / 2, -PX + SV_W / 2, BODY_MID_Y - SV_TAB_SPAN / 2, BODY_MID_Y + SV_TAB_SPAN / 2, -2.5, 0)
    spline = cyl(P_A[0], P_A[1], 4.8, SERVO_TOP, GEAR_Z0)
    hub = cyl(P_A[0], P_A[1], HORN_HUB_D, GEAR_Z0, GEAR_Z0 + HORN_HUB_H)
    return fuse(b, tabs, spline, hub)


# ---------------------------------------------------------------------------
# Checks
# ---------------------------------------------------------------------------
def distance(a, b):
    try:
        return a.distance(b)
    except AttributeError:
        from OCP.BRepExtrema import BRepExtrema_DistShapeShape
        d = BRepExtrema_DistShapeShape(a.wrapped, b.wrapped)
        d.Perform()
        return d.Value()


def overlap(a, b):
    return a.intersect(b).Volume()


def posed(shape, pivot, deg):
    return shape.rotate((pivot[0], pivot[1], 0), (pivot[0], pivot[1], 1), deg)


def rot_point(p, pivot, deg):
    t = math.radians(deg)
    x, y = p[0] - pivot[0], p[1] - pivot[1]
    return (pivot[0] + x * math.cos(t) - y * math.sin(t), pivot[1] + x * math.sin(t) + y * math.cos(t))


def run_checks(fa, fb, bs, sv):
    print("\nChecks (finger A opens counter-clockwise seen from +Z, finger B mirrors it)")
    ga = gear_solid(GEAR_Z0, GEAR_T).translate((-PX, PIVOT_Y, 0))
    gb = gear_solid(GEAR_Z0, GEAR_T, 180.0 / Z_T).translate((PX, PIVOT_Y, 0))
    steps = [OPEN_DEG * i / 28 for i in range(29)]
    worst = {"fingers": 0.0, "gears": 0.0, "A-base": 0.0, "B-base": 0.0, "A-servo": 0.0}
    gear_gap = []
    for th in steps:
        a, b = posed(fa, (-PX, PIVOT_Y), th), posed(fb, (PX, PIVOT_Y), -th)
        worst["fingers"] = max(worst["fingers"], overlap(a, b))
        worst["A-base"] = max(worst["A-base"], overlap(a, bs))
        worst["B-base"] = max(worst["B-base"], overlap(b, bs))
        worst["A-servo"] = max(worst["A-servo"], overlap(a, posed(sv, (-PX, PIVOT_Y), 0)))
        ga_t, gb_t = posed(ga, (-PX, PIVOT_Y), th), posed(gb, (PX, PIVOT_Y), -th)
        worst["gears"] = max(worst["gears"], overlap(ga_t, gb_t))
        gear_gap.append(distance(ga_t, gb_t))
    for k, v in worst.items():
        print(f"  overlap {k:8s}: {v:.4f} mm^3  {'OK' if v < 0.01 else 'CLASH'}")
    print(f"  gear tooth gap over the full travel: {min(gear_gap):.3f} .. {max(gear_gap):.3f} mm "
          f"({'meshing' if max(gear_gap) < 0.3 else 'TEETH LOSE CONTACT'})")
    print(f"  servo vs base overlap: {overlap(sv, bs):.4f} mm^3")

    # Jaw opening: inner corners of finger A's pad, mirrored for B.
    for label, th in (("closed", 0.0), ("open", OPEN_DEG)):
        front = rot_point((-CLOSED_GAP / 2, PAD_Y1), P_A, th)
        back = rot_point((-CLOSED_GAP / 2, PAD_Y0), P_A, th)
        print(f"  {label:6s} ({th:4.1f} deg): jaw gap {2 * -front[0]:5.1f} mm at the tips, "
              f"{2 * -back[0]:5.1f} mm at the back of the pads; tips at Y = {front[1]:.1f}")


def report(fa, fb, bs):
    print("\nSummary")
    lever = math.hypot(PAD_X - P_A[0], (PAD_Y0 + PAD_Y1) / 2 - P_A[1])
    print(f"  claw length from mount face: {PAD_Y1:.1f} mm (grip centre at Y = {(PAD_Y0 + PAD_Y1) / 2:.1f})")
    print(f"  finger lever (pivot to pad centre): {lever:.1f} mm")
    for torque in (2.2, 2.8):  # MG90S kg*cm at 4.8 V and 6 V
        f = torque * 9.81 / (2 * lever / 10)
        print(f"  stall grip force with {torque} kg*cm: {f:.1f} N per jaw")
    print("  100 g object needs about 1.2 N per jaw on bare PLA (friction ~0.4), "
          "0.6 N with rubber/TPU pads (~0.8)")
    for name, s in (("base", bs), ("finger A", fa), ("finger B", fb)):
        v = s.Volume() / 1000
        print(f"  {name:9s}: {v:5.1f} cm^3, {v * 1.24:4.1f} g solid PLA (about {v * 1.24 * 0.6:4.1f} g at typical infill)")


# ---------------------------------------------------------------------------
def main():
    os.makedirs(OUT, exist_ok=True)
    print("Building ...")
    fa, fb, bs, sv = finger_a(), finger_b(), base(), servo_dummy()
    for name, s in (("finger_a", fa), ("finger_b", fb), ("claw_base", bs)):
        if not s.isValid():
            print(f"  WARNING: {name} is not a valid solid")
        cq.exporters.export(cq.Workplane().add(s), os.path.join(OUT, name + ".stl"), tolerance=0.02, angularTolerance=0.1)
        cq.exporters.export(cq.Workplane().add(s), os.path.join(OUT, name + ".step"))

    asm = cq.Assembly(name="claw")
    asm.add(bs, name="claw_base", color=cq.Color(0.55, 0.6, 0.68))
    asm.add(fa, name="finger_a", color=cq.Color(0.18, 0.44, 0.82))
    asm.add(fb, name="finger_b", color=cq.Color(0.24, 0.56, 0.84))
    asm.add(sv, name="mg90s_dummy_not_printed", color=cq.Color(0.15, 0.15, 0.15))
    asm.save(os.path.join(OUT, "claw_assembly.step"))

    view = cq.Workplane().add(cq.Compound.makeCompound([bs, fa, fb, sv]))
    for name, d in (("preview_iso", (1, -1.3, 1.1)), ("preview_top", (0, 0, 1)), ("preview_side", (1, 0, 0))):
        cq.exporters.export(view, os.path.join(OUT, name + ".svg"),
                            opt={"projectionDir": d, "width": 900, "height": 700, "showHidden": False,
                                 "strokeWidth": 0.4})
    print("Exported to", OUT)

    if "--quick" not in sys.argv:
        run_checks(fa, fb, bs, sv)
    report(fa, fb, bs)


if __name__ == "__main__":
    main()
