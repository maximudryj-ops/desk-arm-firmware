# Desk arm firmware (ESP32 + PCA9685)

Firmware core for the 6-servo desk arm: per-joint calibration saved to flash,
soft limits, speed- and acceleration-limited moves, staggered power-up,
e-stop, a serial command interface, and kinematics (`goto x y z`). The
kinematics are only as accurate as the calibration and the arm measurements.

## Wiring

| From | To |
| --- | --- |
| ESP32 GPIO 21 | PCA9685 SDA |
| ESP32 GPIO 22 | PCA9685 SCL |
| ESP32 3V3 | PCA9685 VCC (logic) |
| ESP32 GND | PCA9685 GND, and the common ground of both buck converters |
| 6 V rail | PCA9685 V+ |
| 7.4 V rail (optional) | shoulder DS3235 red lead only. Its channel on the PCA9685 carries signal and ground only |

Channels: 0 yaw, 1 shoulder, 2 elbow, 3 wrist pitch, 4 wrist roll, 5 gripper.
Optional e-stop button: set `ESTOP_PIN` in `src/config.h` (for example 27)
and wire a normally-open button from that pin to GND.

## Build and flash

Python 3.12, git and PlatformIO Core are installed. The project folder path is
too long for Windows, so the build files go to a short folder instead:

```powershell
$env:PLATFORMIO_WORKSPACE_DIR = "$env:USERPROFILE\.pio-deskarm"
& "$env:APPDATA\Python\Python312\Scripts\pio.exe" run -t upload
& "$env:APPDATA\Python\Python312\Scripts\pio.exe" device monitor
```

Serial runs at 115200 baud. Type `help`.

## Simulator

`sim/` runs the real firmware (`src/*.cpp`, unchanged) on the PC and shows the
arm in 3D in the browser:

```powershell
& "$env:LOCALAPPDATA\Programs\Python\Python312\python.exe" sim\run_sim.py
```

It rebuilds automatically when the firmware changes (needs g++, installed via
`winget install BrechtSanders.WinLibs.POSIX.UCRT`), then opens
http://127.0.0.1:8765. You get the same serial commands, buttons and sliders,
and a "reset board" button. Saved calibration survives a reset, as on the
real board; it is stored in `sim/build/`.

How it works:
- `sim/shim/` replaces only the hardware layer (Arduino, I2C, PCA9685,
  flash). `sim/host/sim_host.cpp` connects the firmware's Serial to the
  terminal and reports the pulse on every channel 50 times a second.
- `sim/viewer.html` turns those pulses into servo motion. The `HW` table at
  the top of its script describes the physical servos: travel, speed,
  direction and horn offset. Change it to rehearse calibration, for example
  with a reversed servo or a horn fitted one spline off. The dropdown switches
  the shoulder and elbow between 270° and 180° units.
- Warnings: arm below the desk, pitch joints beyond the ±45° CAD check, servo
  at its end stop, and how far each servo jumps when it is powered.

Not modelled: gravity (a limp joint stays put), torque, stall current, I2C
timing, and collisions between the arm's own parts. The gripper tip length
(about 470 mm from the desk) is an estimate.

For scripted tests, pipe commands into the program. `#wait ms` pauses between
commands:

```powershell
Get-Content my_test.txt | .\sim\build\arm_sim.exe --no-telemetry
```

## How power-up works

Hobby servos don't report their position, so the first pulse makes a servo
jump to wherever that pulse says. The firmware keeps the jump small:

1. At boot every servo is limp (no pulses).
2. `wake` energizes the joints one at a time, 0.6 s apart, from the gripper
   down to the yaw. Each joint starts at its **rest pose**, which should match
   where the arm sits when it's unpowered.
3. Then the arm moves slowly to the home pose.
4. `rest` moves back to the rest pose and releases the servos.

Speed starts at 50 %. Shoulder and elbow have the lowest speed and
acceleration limits.

## First bring-up (do this with the horns OFF)

1. Set both buck converters with a meter before plugging in any servo.
2. Flash, open the monitor, check that the PCA9685 is found, then send `wake`.
   With default calibration, every servo goes to about 1500 us.
3. For each joint:
   1. Use `jogus J us` to move the servo until the joint would sit at 0 deg
      (the straight-up CAD pose), then fit the horn or link there. Send
      `cal zero J`.
   2. Use `jogus` to move it to a known angle you can measure, for example
      45 deg, then send `cal span J 45`. This measures the servo's real
      us-per-degree, so 180-degree and 270-degree servos both work. If
      positive went the wrong way, send `cal flip J`.
   3. Check it: `move J 20`, `move J -20`, `move J 0`.
   4. Set safe limits with `limit J min max`. The CAD clash checks only cover
      plus or minus 45 deg on the pitch joints.
4. Find a supported rest pose, move the arm there, send `setrest`, then `save`.

Sign convention: yaw is counter-clockwise seen from above. Shoulder, elbow and
wrist pitch tip the arm toward +X. The gripper is positive = open.

## Commands

| Command | What it does |
| --- | --- |
| `wake` / `home` / `rest` | power up, go home, park and go limp |
| `stop` | freeze where it is |
| `estop` / `clear` | latched stop, then un-latch it |
| `release` | go limp now (the arm may fall) |
| `move J deg`, `jog J delta` | move one joint |
| `moveall a b c d e f` | coordinated move, `*` keeps a joint |
| `speed pct` | 5-100 % |
| `grip open`, `grip close` | open fully, close slowly to a 1 mm gap |
| `grip width mm` | set the jaw gap at the tips (1-62 mm) |
| `grip hold mm` | close slowly on an object that wide, aiming 2 mm tighter for a light squeeze |
| `grip` | gripper angle and jaw gap |
| `where` | position of the middle of the jaws (mm) and the claw pitch |
| `goto x y z [pitch]` | move the jaws there; leave out pitch to get the closest one that fits |
| `status`, `cal` | current state, calibration table |
| `jogus J us` | raw pulse, ignores soft limits (calibration only) |
| `cal zero J`, `cal span J deg`, `cal flip J` | calibrate |
| `limit J min max`, `sethome J deg`, `setrest [J deg]` | limits and poses |
| `save`, `load`, `defaults` | flash storage |

Joints can be `0`-`5` or `yaw shoulder elbow wpitch wroll grip`. Replies start
with `OK` or `ERR`. `DONE` is printed when a move finishes, so a PC program
can drive the arm later.

## Gripper

The claw from `cad/claw.py` is on PCA9685 channel 5 (MG90S). Its horn turns
finger A directly, so the gripper angle is the finger angle: 0 deg = jaws 1 mm
apart, 35 deg = fully open (62 mm at the tips). These numbers live in
`src/config.h` (`GRIP_CLOSED_DEG`, `GRIP_OPEN_DEG`, jaw geometry) and in
`sim/viewer.html` (`GRIP`, `CLAW`, `jawGapMm`); keep the two in step if the
CAD changes.

- The gripper is never driven past 0 deg (the jaws would push into each other
  and stall the servo) or past 35 deg, whatever the soft limits in flash say.
  `limit grip` refuses values outside 0-35.
- Every closing move runs at 15 deg/s or less (`GRIP_CLOSE_VEL`), whichever
  command caused it. Opening uses the normal speed.
- Holding an object means the servo keeps pushing (the gears don't lock).
  Use `grip hold W` with the object's width rather than `grip close`, so the
  servo only pushes a few degrees past contact. `GRIP_SQUEEZE_MM` sets how
  hard.
- With the horn off, find the closed position with `jogus grip us`, fit finger
  A with the jaws 1 mm apart, then `cal zero grip`. Open to the CAD stop and
  `cal span grip 35`.

## Kinematics

`src/kinematics.cpp` turns joint angles into the position of the middle of
the jaws (forward) and back (inverse). Coordinates are in mm from the desk
directly under the yaw axis: +Z up, +X where the arm leans at positive
shoulder angles with yaw 0. Pitch is the claw's angle above horizontal: 0 =
level, pointing away from the base, -90 = straight down.

- `where` prints the current position and pitch. The simulator shows the same
  numbers above the 3D view.
- `goto x y z pitch` moves yaw, shoulder, elbow and wrist pitch together so the
  jaws end up there. Wrist roll and the gripper stay where they are. Without a
  pitch it keeps the current claw angle if it can, otherwise it uses the
  closest angle that fits.
- It only picks angles inside each joint's soft limits, and says whether a
  point is out of reach or only needs a joint past its limits.
- The jaws move in a curve, not a straight line: each joint simply turns to
  its new angle.
- Geometry is the `ARM_*` numbers in `src/config.h`, the same as the `G`
  table in `sim/viewer.html`. The wrist-to-roll-horn distance
  (`ARM_ROLL_FACE`, 45 mm) is still an estimate: measure it, or `goto` lands
  off by the error.

With the default ±45° limits on shoulder, elbow and wrist pitch, the jaws can
only reach a narrow band: about 375-425 mm above the desk close to the base,
down to about 125 mm at 300 mm out, and nothing past about 330 mm. The claw
can't point lower than 45° down, and the desk itself is out of reach. `goto` works
anywhere once the limits are widened with `limit J min max`, after checking
in CAD that the parts don't hit.

Tests: `g++ -std=gnu++17 -O2 -Wall -I src test/kinematics_test.cpp src/kinematics.cpp -o kin_test && ./kin_test`

## Still unverified

- Servo travel: the shoulder (DS3235) and elbow (DS3218) default to the
  270-degree scale. If they are 180-degree units they move less than
  commanded, which is the safe direction. `cal span` fixes it either way.
- Gripper open/close range and direction.
- The PCA9685 oscillator is set to 27 MHz. Real boards vary; calibration
  absorbs most of the error.
- No current sensing. A stalled DS3235 draws about 2.3 A. Watch for stalls,
  and keep the speed low until the limits are proven.
