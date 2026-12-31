# RC Wheel Loader: improved firmware

This is a fork of [ProfBoots/Mini-Wheel-Loader](https://github.com/ProfBoots/Mini-Wheel-Loader), the ESP32 code for the 3D printed RC Mini Wheel Loader by ProfBoots. It drives the same loader with the same PS4 or PS5 controller, and adds smoother driving, safety stops, wireless uploads and a live log over Bluetooth.

The original files are still here and unchanged:

| File | What it is |
|---|---|
| `Mini-Loader.ino` | Original ProfBoots sketch |
| `use_if_PCB_ordered_before_3_6_2026.ino` | Original ProfBoots sketch for older boards |
| `Wheel-Loader/` | Improved sketch, currently V17 |

> **Board version:** the improved sketch is for the PCB ordered after March 6, 2026, which uses pin 19 for the bucket. On an older board, change the `19` in the `bucket` line to `5`.

## What is improved

**Driving**
- Smooth acceleration and braking, and a slow mode.
- The arm and bucket start softly. With L2 and R2, the further you pull, the faster they move.
- The steering turns smoothly and stops just before its mechanical end stops, so the servo doesn't push against them and overload the 5 V supply.
- Steering trim is saved, and the controller stays paired after a restart.
- When the loader stands still, the wheels go slightly past the centre and back, so tyre friction doesn't keep them off centre.
- Turn signals start at 10 degrees of steering, in both steering modes.

**Quick coupler**
- The servo stays on while the coupler is unlocked. With the original code it could lock again after 2 seconds.
- The servo turns less: it locks at 40 degrees and unlocks at 85 degrees.

**Reverse beeper**
- An optional beeper on the free RPR terminal sounds while the loader drives backward, and its volume can be set.

**Safety: the motors stop by themselves**
- when the controller is switched off or silent for 250 ms
- when the connection is too weak (fewer than 50 messages per second). Let go of the sticks and buttons once before it drives again.
- when the program freezes. The ESP32 then also restarts after a few seconds.

**Updates and troubleshooting**
- Upload new code over WiFi, with a setup page to choose your network. Start and leave WiFi mode with the controller.
- The controller rumbles 3 times when its battery is at 10%, and the log shows its battery.
- Live log over Bluetooth while you drive.
- Each board has its own name, such as `wheel-loader-1a2b`, for WiFi and Bluetooth.

## Versions

Every version is one commit. Click a version to see its files.

| Version | Main changes |
|---|---|
| [V4](https://github.com/sanglierlux/Mini-Wheel-Loader/tree/30cd06c/Wheel-Loader) | New sketch: smooth driving, saved trim, safety stop, WiFi upload, Bluetooth log |
| [V5](https://github.com/sanglierlux/Mini-Wheel-Loader/tree/ca96c9d/Wheel-Loader) | Own name for each board, ESP32 LED shows the WiFi state, stronger Bluetooth signal |
| [V6](https://github.com/sanglierlux/Mini-Wheel-Loader/tree/249f0e6/Wheel-Loader) | Clearer LED patterns |
| [V8](https://github.com/sanglierlux/Mini-Wheel-Loader/tree/7acd4cc/Wheel-Loader) | Weak-connection and freeze protection, earlier turn signals, button guide in the code |
| [V9](https://github.com/sanglierlux/Mini-Wheel-Loader/tree/ee52956/Wheel-Loader) | Steering end stops, softer and finer steering |
| [V10](https://github.com/sanglierlux/Mini-Wheel-Loader/tree/f68fa81/Wheel-Loader) | More exact return to the steering centre, password in a separate file |
| [V11](https://github.com/sanglierlux/Mini-Wheel-Loader/tree/14c945d/Wheel-Loader) | Steering goes slightly past the centre and back, WiFi mode from the controller |
| [V12](https://github.com/sanglierlux/Mini-Wheel-Loader/tree/20f6478/Wheel-Loader) | Quick coupler stays unlocked, servo turns less |
| [V13](https://github.com/sanglierlux/Mini-Wheel-Loader/tree/75e9d85/Wheel-Loader) | Quick coupler unlocks at 95 degrees |
| [V14](https://github.com/sanglierlux/Mini-Wheel-Loader/tree/cc784c2/Wheel-Loader) | Quick coupler locks at 40 degrees and unlocks at 85 |
| [V15](https://github.com/sanglierlux/Mini-Wheel-Loader/tree/4e41d11/Wheel-Loader) | Controller battery in the log |
| [V16](https://github.com/sanglierlux/Mini-Wheel-Loader/tree/c1967f2/Wheel-Loader) | Rumble when the controller battery is low |
| [V17](Wheel-Loader) | Reverse beeper on the RPR terminal |

The missing numbers were test versions. One of them kept WiFi on while driving. WiFi and the controller share one radio, and that made the controls lag, so WiFi is now off while you drive.

## Controls

| Control | Action |
|---|---|
| Left stick up/down | Drive |
| Right stick left/right | Steer |
| L1 / L2 | Arm |
| R1 / R2 | Bucket |
| Cross / Triangle | Attachment motor while held |
| Circle / Square, 3 quick presses | Attachment motor stays on. Press either once to stop. |
| D-pad left/right | Steering trim, saved |
| D-pad down / up, 3 quick presses | Unlock / lock the quick coupler. Lock it again soon, because the servo stays on while it is unlocked. |
| L3 (press the left stick) | Steering mode: follow the stick, or hold position |
| R3 (press the right stick) | Lights: on, turn signals, hazards, off |
| Options | Slow mode on or off |
| Share + Options, hold 3 seconds | Stop driving and switch WiFi mode on |
| PS, in WiFi mode | Go back to driving |

To pair a controller, hold Share and PS until its light flashes quickly.

## Installation

1. In the Arduino IDE, install the board package **esp32_bluepad32**, version **4.1.0**. The [Bluepad32 documentation](https://bluepad32.readthedocs.io/) explains how.
2. Install the libraries **ESP32Servo** by Kevin Harrington (tested with 6.0.0) and **WiFiManager** by tzapu (tested with 2.0.17).
3. Open `Wheel-Loader/Wheel-Loader.ino`. Keep the files of that folder together.
4. Select **esp32_bluepad32 > ESP32 Dev Module** and the partition scheme **Minimal SPIFFS (1.9MB APP with OTA)**.
5. **Set your own upload password.** Create a file `Secrets.h` next to the sketch with this line. Git ignores that file.
   ```cpp
   const char *UPDATE_PASSWORD = "your password";
   ```
6. Set the steering stops for your loader, as described below.
7. Upload the first time over USB, with the wheels off the ground.

### Set your steering stops

`STEERING_STOP_LEFT` and `STEERING_STOP_RIGHT` were measured on one loader, and yours will differ a little. They are servo angles from the middle, as `steer` in the log shows them.

Start with small values, such as -15 and 15. Raise them a few degrees at a time until the steering almost reaches its mechanical stop on each side. If the servo hums at full lock, go back a little.

For softer steering, lower `STEERING_SPEED`. If the wheels stop before the centre or end up on the other side, change `STEERING_PAST_CENTER_FROM_RIGHT` and `STEERING_PAST_CENTER_FROM_LEFT`.

### Check your quick coupler

`COUPLER_LOCKED` and `COUPLER_UNLOCKED` were also set on one loader. The original code uses 10 and 115 degrees. Before you lift an attachment, check that the pins go all the way in when locked and release it when unlocked.

### Connect a reverse beeper (optional)

Use an **active 3-24 V beeper** with two wires, the kind that sounds by itself when it gets power. Connect it to the **RPR** terminal, with plus on the side next to **BLD-T**. This terminal gives the battery voltage, so never connect a 3.3 V or 5 V module there.

Before you connect it, check the polarity with a multimeter: with the wheels off the ground, drive backward and measure the DC voltage on RPR. It must be positive during each beep. If it is negative, swap the two wires or set `BEEPER_REVERSED` to `true`.

`BEEPER_VOLUME` sets the volume in percent, and 0 switches the beeper off.

## Upload over WiFi

1. Hold **Share + Options** for 3 seconds, or press **BOOT** on the ESP32. The controls switch off and WiFi switches on.
2. The first time, join the open network `wheel-loader-xxxx` with a phone and choose your WiFi on the setup page.
3. When the LED gives one short flash every 2 seconds, choose the `wheel-loader-xxxx` network port in the Arduino IDE and upload.
4. The loader restarts and is ready to drive. To leave WiFi mode without an upload, press PS on the controller or BOOT. If the controller switches off, press PS once more.

## Live log over Bluetooth

Connect to `wheel-loader-xxxx` with a Bluetooth LE terminal that supports the Nordic UART service, for example Bluefruit Connect on a phone or NeutralNUS Terminal on a PC. The same log goes to USB at 115200 baud.

A good connection shows about 150 messages per second (`msg/s`). If it stays far below that, try another ESP32. One of our two test boards had a poor radio, and the controls lagged on it.

## Check your battery voltage

The motors get the battery voltage directly through the DRV8833 drivers. [Texas Instruments](https://ti.com/document-viewer/DRV8833/datasheet) recommends at most **10.8 V** for this chip, with an absolute maximum of **11.8 V**. Three full lithium-ion cells in series give **12.6 V**, so check your voltage before you charge them fully.

## Credits

The loader, its PCB and the original code are by [ProfBoots](https://github.com/ProfBoots). This fork is not an official ProfBoots project. The original repository has no licence file, so this fork doesn't add one.

It uses [Bluepad32](https://github.com/ricardoquesada/bluepad32) by Ricardo Quesada, [ESP32Servo](https://github.com/madhephaestus/ESP32Servo) by Kevin Harrington, and [WiFiManager](https://github.com/tzapu/WiFiManager) by tzapu. The improved version was written with the help of Claude, an AI assistant by Anthropic.
