# Desk arm

Code for a six-joint desk arm: a stepper base, five servos and a two-finger
claw, run by an ESP32. It shows up in Home Assistant through ESPHome, and a
handheld controller with two joysticks can drive it too. The arm code is C++.

**Setting up and using the arm: [esphome/README.md](esphome/README.md).**

## What each part does

| Part | What it does |
| --- | --- |
| `esphome/desk-arm.yaml` | The arm's ESP32: pins, Wi-Fi, Home Assistant buttons and sliders, controller link |
| `esphome/handheld-controller.yaml` | The controller's ESP32: reads the sticks and buttons, sends them to the arm |
| `esphome/components/desk_arm/` | The arm code (below) |
| `sim/` | Simulator: the same arm code on a PC, with a 3D view and an on-screen controller |
| `test/arm_test.cpp` | Tests of the arm code against a pretend arm |
| `cad/` | The claw's CAD script, and the printable claw and controller parts ([cad/README.md](cad/README.md)) |

Inside `esphome/components/desk_arm/`, from the bottom up:

| File | What it does |
| --- | --- |
| `config` | Every size, joint limit and speed, and what a calibration holds. **Change numbers here** |
| `kinematics` | Joint angles to jaw position and back; refuses poses that fold the arm into itself or touch the table |
| `motion` | Moves the joints smoothly: single joints, all together, straight lines, joystick driving, braking |
| `robot` | What the arm does when: wake, home the base, go home, rest, stop button, controller |
| `console` | Typed commands such as `goto 200 0 80 -90` |
| `hardware.h` | The short list of things the code needs from the electronics |
| `hardware_esp32` | Those things on the real board: servo board, stepper pulses, switch, stop button, flash |
| `desk_arm`, `__init__.py` | Connect all of it to ESPHome |

Only the last two rows know about the ESP32. The simulator and the tests
replace them and run everything else unchanged.

## Joint limits

| Joint | Range | Motor |
| --- | --- | --- |
| base | -170° to 170° | NEMA 17 stepper, 5:1 gear |
| shoulder | -45° to 95° | DS3235MG servo |
| elbow | 0° to 120° | DS3218 servo |
| wrist pitch | -90° to 90° | DS3218 servo |
| wrist roll | -90° to 90° | MG90S servo |
| claw | 0° (1 mm gap) to 35° (62 mm) | MG90S servo |

Also, on every move: elbow + wrist pitch stays at 140° or less, shoulder +
elbow at 190° or less, and every part at least 3 mm above the table.
All joints at 0° is the arm straight up. Positive tips it forward.

## Simulator

```
python sim/run_sim.py
```

Needs Python and g++ (on Windows: `winget install BrechtSanders.WinLibs.POSIX.UCRT`).
It builds the arm code, then opens http://127.0.0.1:8765.

- Press **wake** and wait for `DONE`, then use the sliders or type commands.
- To use the on-screen controller, tick **Controller mode**. Drag the sticks,
  or use WASD for the left one and the arrow keys for the right one. Its wake
  button gives the right stick to the wrist (tilt and roll), and back.
- **press STOP button** is the real stop button. Release it, then `wake`.
- Type `#switch 1` to unplug the base switch and `#switch 0` to plug it back in.
- To practise calibration, change the `HW` table in `sim/viewer.html`, for
  example a servo that turns the wrong way.

It does not model gravity, motor strength or objects.

## Tests

GitHub runs these on every push, and compiles the firmware for both ESP32s.

```
C=esphome/components/desk_arm
g++ -std=gnu++17 -O2 -I $C test/arm_test.cpp $C/{config,kinematics,motion,robot,console}.cpp -o arm_test && ./arm_test
```
