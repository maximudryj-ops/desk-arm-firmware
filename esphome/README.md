# Desk arm on ESPHome + handheld controller

This folder turns the desk arm into an ESPHome device that shows up in Home
Assistant, and adds a handheld controller (its own ESP32 with two joysticks
and three buttons) that drives the arm directly.

```
 Home Assistant  <--Wi-Fi (ESPHome API)-->  arm ESP32  <--ESP-NOW--  controller ESP32
   buttons, sliders,                         PCA9685 +                 2 sticks,
   "Controller mode" switch                  6 servos                  3 buttons
```

**Two modes**, picked with the **Controller mode** switch in Home Assistant:

| Controller mode | Who drives the arm | Ignored |
| --- | --- | --- |
| off | Home Assistant buttons and sliders | the controller |
| on | the handheld controller | Home Assistant buttons and sliders |

**Stop** in Home Assistant works in both modes.

The original USB/serial firmware in `../src` is unchanged and still useful
for calibration (see [Calibration](#calibration)).

## Files

| File | What it is |
| --- | --- |
| `desk-arm.yaml` | ESPHome config for the arm's ESP32: Wi-Fi, Home Assistant entities, controller link |
| `handheld-controller.yaml` | ESPHome config for the controller's ESP32: sticks, buttons, sending to the arm |
| `components/desk_arm/` | The arm code as an ESPHome component. `desk_arm.h/.cpp` are new; the rest are copies of `../src` |
| `secrets.example.yaml` | Template for `secrets.yaml` (Wi-Fi and keys). `secrets.yaml` is git-ignored: this repo is public |
| `ha-dashboard-section.yaml` | Dashboard section with the arm's buttons, switch and sliders, to paste into a Home Assistant dashboard |
| `sync-core.sh` | Copies the shared arm code from `../src` into the component |

## Controls

| Input | What it does |
| --- | --- |
| Wake button | Energize the servos one by one, then go to the home pose |
| Home button | Go to the home pose |
| Rest button | Go to the rest pose, then let the servos go limp |
| Left stick left/right | Turn the turret (base) left/right |
| Left stick up/down | Move the claw straight up/down |
| Right stick left/right | Close/open the claw (closing is always slow) |
| Right stick up/down | Move the claw straight forward/back |

"Straight" means the shoulder, elbow and wrist pitch move together (inverse
kinematics, `kinematics.cpp`) so the jaws travel in a line instead of an arc,
and the claw keeps its angle. At the edge of the reach or a joint limit the
arm simply stops moving that way. With today's ±45° shoulder/elbow/wrist
limits the straight-line range is small; widening the limits in
`config.cpp` (after checking for clashes in CAD) gives it more room.

Stick speed scales with how far you push it (squared, for fine control near
center) and with the **Speed** slider in Home Assistant.

If the controller goes quiet for 0.3 s (switched off, out of range) the arm
stops.

## Home Assistant entities (arm)

| Entity | Type | Notes |
| --- | --- | --- |
| Controller mode | switch | Remembered across reboots |
| Wake, Home, Rest, Stop | buttons | Ignored in controller mode, except Stop |
| Base, Shoulder, Elbow, Wrist pitch, Wrist roll, Claw | number sliders (°) | Show the current target; setting one moves that joint |
| Speed | number (%) | 5-100, scales speed and acceleration |
| State | text | asleep / waking / active / resting |
| Controller connected | binary sensor | On while packets arrive from the controller |

## Setup

1. Copy `secrets.example.yaml` to `secrets.yaml` and fill it in. If you use
   ESPHome Device Builder, put these files in its config folder (or merge the
   keys into the `secrets.yaml` it already has).
2. Flash `desk-arm.yaml` to the arm's ESP32 and `handheld-controller.yaml` to
   the controller's ESP32 (first time over USB, then over Wi-Fi).
3. Each device prints its MAC address in its log at boot ("MAC Address").
   Put the controller's in `controller_mac` in `desk-arm.yaml`, and the arm's
   in `arm_mac` in `handheld-controller.yaml`, then flash both again.
   ESP-NOW only accepts packets from addresses listed there.
4. Add both devices in Home Assistant (Settings > Devices > ESPHome; they are
   usually discovered automatically). Put the arm's entities on a dashboard.
5. If a stick drifts at rest, adjust `center` in the `joystick_position`
   filter (the sensors in Home Assistant should read 0 % when untouched).

Both boards must join the **same Wi-Fi network**: ESP-NOW has to use the
channel the router picked, and being on the same network takes care of that.

## Wiring

Arm (unchanged): PCA9685 on SDA 21 / SCL 22, servos on channels 0-5
(base, shoulder, elbow, wrist pitch, wrist roll, claw). See `../src/config.h`.

Controller: `handheld-controller.yaml` is the existing "handheld-controller"
device's config with the arm link added, so its joystick sensors still show in
Home Assistant.

| Part | Pin |
| --- | --- |
| Left stick X / Y | GPIO32 / GPIO33 |
| Right stick X / Y | GPIO34 / GPIO35 |
| Wake / Home / Rest button | GPIO25 / GPIO26 / GPIO27 (placeholders: set `wake_pin` etc. at the top of the file to your wiring), other leg to GND |
| Stick modules | +5V pin to **3V3** (not 5 V), GND to GND |

Only GPIO32-39 work for the sticks while Wi-Fi is on (the ESP32's second ADC
is used by Wi-Fi).

## How to change things

| I want to... | Edit |
| --- | --- |
| Reverse a stick direction | add or remove `multiply: -1` on that sensor in `handheld-controller.yaml` (or flip the `PAD_*_SIGN` values in `components/desk_arm/desk_arm.h`) |
| Change the dead zone or stick calibration | `deadzone`, `minimum`, `center`, `maximum` in the `joystick_position` filter in `handheld-controller.yaml` |
| Use other controller pins | the sensor `pin:` lines and the button pin substitutions in `handheld-controller.yaml` |
| Change straight-line stick speed | `PAD_LINEAR_SPEED` in `components/desk_arm/desk_arm.h` |
| Change turret/claw stick speed | that joint's `vel`/`acc` in `../src/config.cpp`, then run `sync-core.sh` |
| Change which stick does what | `service_controller_()` in `components/desk_arm/desk_arm.cpp` |
| Change the lowest height the sticks allow | `PAD_MIN_Z` in `components/desk_arm/desk_arm.h` |
| Add a button or slider in Home Assistant | a `button:` / `number:` entry in `desk-arm.yaml` calling a method of `DeskArm` (see `desk_arm.h`) |
| Change joint limits, home or rest poses | `../src/config.cpp`, then run `sync-core.sh` (and update the slider ranges in `desk-arm.yaml`) |
| Change the controller's packet | the `interval:` lambda in `handheld-controller.yaml` **and** `on_controller_packet()` in `desk_arm.cpp`, together |

**Shared code:** `arm.*`, `config.*`, `kinematics.*` and `storage.*` in
`components/desk_arm/` are copies of the files in `../src` (ESPHome only
builds files inside the component's own folder). Edit them in `../src`, then
run `./sync-core.sh`. The CI build fails if the copies drift apart.

## Calibration

The ESPHome build reads the calibration that the USB firmware's `save`
command stores in flash (servo zero, direction, limits, home and rest). To
calibrate: flash the USB firmware from `../src`, run the `cal` commands over
serial and `save`, then flash ESPHome again. If no saved calibration is found
(the log says "compiled defaults"), the defaults in `config.cpp` are used.

## Controller packet

The controller sends 8 bytes to the arm every 50 ms:

| Byte | Meaning |
| --- | --- |
| 0, 1 | `'D'`, `'A'` |
| 2 | version, 1 |
| 3-6 | left X, left Y, right X, right Y: the controller's joystick sensors (%), signed, -100..100, right/up positive |
| 7 | buttons: bit 0 wake, bit 1 home, bit 2 rest (1 = held) |

The arm acts on a button when it goes down, not while it is held.
