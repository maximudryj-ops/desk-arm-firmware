# Setting up and using the arm

```
Home Assistant  <-- Wi-Fi -->  arm ESP32  <-- ESP-NOW --  controller ESP32
buttons, sliders,              stepper base,              2 sticks,
Controller mode switch         5 servos                   3 buttons
```

## Wiring

**Arm** (pins are set in `desk-arm.yaml`)

| ESP32 pin | Goes to |
| --- | --- |
| 21, 22 | PCA9685 SDA, SCL (its VCC to 3V3) |
| 25, 26, 33 | TMC2209 STEP, DIR, EN |
| 32 | Base switch, NC contact; the switch's C contact to GND |
| 27 | Stop button, normally open, other side to GND |

Servos on the PCA9685: 1 shoulder, 2 elbow, 3 wrist pitch, 4 wrist roll,
5 claw. Output 0 stays empty. All grounds are joined.

**Controller** (`handheld-controller.yaml`)

| ESP32 pin | Goes to |
| --- | --- |
| 32, 33 | Left stick X, Y |
| 34, 35 | Right stick X, Y |
| 25, 26, 27 | Wake, home, rest buttons to GND. Placeholders: set yours at the top of the file |

Power the stick modules from **3V3**, not 5 V.

## Install

1. Copy `secrets.example.yaml` to `secrets.yaml` and fill it in. Never commit it.
2. Flash `desk-arm.yaml` and `handheld-controller.yaml`, by USB the first time.
3. Each board prints its MAC address in its log. Put the controller's in
   `desk-arm.yaml` (`controller_mac`) and the arm's in
   `handheld-controller.yaml` (`arm_mac`), then flash both again.
4. Add both devices in Home Assistant. `ha-dashboard-section.yaml` is a ready
   dashboard section for the arm.

Both boards must be on the same Wi-Fi network.

## First power-up and calibration

Servos can't report their angle, so each one jumps to its rest pose when it
gets power. Do the first run with **the servo horns off** and a hand on the
power switch. Type the commands in the **Command** box in Home Assistant.

1. Set both voltage converters with a meter before connecting any servo, and
   the TMC2209 current to about 1 A.
2. Point the base roughly forward and send `wake`. The servos switch on one by
   one, then the base turns counter-clockwise until it finds its switch. If it
   turns clockwise, send `cal flip base`.
3. For each servo: use `jogus J 1500` and nearby numbers to bring the joint to
   0° (straight up; claw closed to 1 mm), fit the horn, and send `cal zero J`.
4. Move it with `jogus` to an angle you can measure, such as 45°, and send
   `cal span J 45`. If it moves the wrong way, send `cal flip J` first.
5. Turn the base to the front with `jog base 5`, then `cal zero base`.
6. Home is in front of the arm with the claw pointing down, 200 mm out and
   100 mm up. For another one, move there and send `sethome`.
7. Move to a pose the arm holds without power and send `setrest`. Until then,
   **rest** keeps the motors on so the arm can't fall.
8. Send `save`.

`jogus` skips the joint limits, so use small steps with it.

## Everyday use

- **Before power-up**, leave the base pointing roughly forward, and the arm in
  its rest pose. The base can turn almost a full circle to find its switch.
- **Wake** powers up, homes the base and goes home. **Rest** parks the arm.
- **Stop** in Home Assistant brakes and holds. The **stop button** on the arm
  does the same and stays on: release it, then wake.
- Neither one cuts the power. Use the power switch for that.
- If the base switch is unplugged or stuck, the other joints still work and
  the base stays still. Fix it, then send `homebase`.

**Controller mode** picks who drives: off is Home Assistant, on is the
controller. Stop always works.

| Controller | What it does |
| --- | --- |
| Left stick left/right | Turn the base |
| Left stick up/down | Claw straight up/down |
| Right stick left/right | Close/open the claw |
| Right stick up/down | Claw straight forward/back |
| Wake, home, rest buttons | As above |
| Wake button while awake | The right stick now **rolls** (left/right) and **tilts** (up/down) the wrist. Press again to go back |

The claw keeps its angle while the sticks move it, and stops at the edge of
its reach. **State** in Home Assistant shows when the right stick has the wrist. If the controller goes quiet for 0.3 s, the arm stops.

## Commands

Joints: `base shoulder elbow wpitch wroll grip`. Answers start with `OK` or
`ERR`, and `DONE` means a move has finished. They show in **Message**; longer
ones are in the device's log.

| Command | What it does |
| --- | --- |
| `wake`, `home`, `rest`, `stop` | As above |
| `release` | Motors off now. **The arm may fall** |
| `homebase` | Find the base position again |
| `move J deg`, `jog J delta` | Move one joint to an angle, or by an amount |
| `moveall a b c d e f` | Move all joints together; `*` keeps one where it is |
| `goto x y z [pitch]` | Put the jaws at a point (mm). Pitch 0 is level, -90 is straight down |
| `line x y z [pitch]` | The same, in a straight line |
| `grip open`, `grip close`, `grip width mm` | Move the claw |
| `grip hold mm` | Close on an object that wide with a light squeeze |
| `speed pct` | 5 to 100; starts at 50 |
| `where`, `status`, `cal` | Jaw position, joints, calibration |
| `jogus J us`, `cal zero J`, `cal span J deg`, `cal flip J` | Calibrate |
| `limit J min max` | Narrow a joint's range (it can't go past the design limits) |
| `sethome`, `setrest` | Store the current pose |
| `save`, `load`, `defaults` | Calibration in flash |

x is forward, y is left and z is up, measured from the table under the middle
of the base. With the claw straight down, the arm reaches the table about 130
to 250 mm out.

Home Assistant automations can call `esphome.desk_arm_move_jaws` with x, y, z,
pitch and straight.

## Changing things

| To change | Edit |
| --- | --- |
| Limits, sizes, speeds | `components/desk_arm/config.cpp` and `config.h`; slider ranges in `desk-arm.yaml`; the same numbers in `sim/viewer.html` |
| Pins | `desk-arm.yaml` or `handheld-controller.yaml` |
| A stick that reads backwards | Add or remove `multiply: -1` on it in `handheld-controller.yaml` |
| Stick centre or dead zone | `joystick_position` in `handheld-controller.yaml` |
| What a stick does | `tickPad()` in `components/desk_arm/robot.cpp` |
| What the controller sends | `handheld-controller.yaml` and `on_controller_packet()` in `components/desk_arm/desk_arm.cpp`, together |
