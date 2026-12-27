# NSD-Dalek — ESP32 unified firmware

> **Note:** This firmware was vibe-coded with the assistance of [Claude](https://claude.ai) (Anthropic). The original four-Arduino design was rewritten, consolidated, and iteratively improved. Use it as a starting point, not gospel.

If something catches fire, a Dalek goes rogue, or your cat gets exterminated — that is entirely your problem. We have already moved on to other projects and accept absolutely no responsibility whatsoever.

None.

Good day.

Dalek_new consolidates the [original](https://github.com/dystechnic/NSD-Dalek) four-Arduino design (ESP-01, Mega, Pro Mini, Nano) into a single ESP32-WROOM-32U on a DevKitC V4 board.

## Hardware

| Component | Details |
|---|---|
| Microcontroller | ESP32-WROOM-32U on DevKitC V4 |
| Motors | 2× NEMA17 via Big Easy Driver |
| Sensors | 3× Maxbotix EZ1 ultrasonic (daisy-chained) |
| Sound | DFPlayer Mini + speaker |
| LED | WS2811 (eyestalk) |
| Antenna | External FPC 2.4GHz via U.FL connector |

See `include/config.h` for all pin assignments.

## Wiring

![Dalek wiring diagram](images/dalek_schema.png)

| Signal | ESP32 pin |
|---|---|
| Sensor trigger (RX of right sensor) | GPIO 32 |
| Sensor PW right / centre / left | GPIO 34 / 35 / 33 |
| Left motor STEP / DIR | GPIO 25 / 26 |
| Right motor STEP / DIR | GPIO 27 / 14 |
| DFPlayer TX to ESP32 | GPIO 17 |
| DFPlayer RX from ESP32 (via 1k) | GPIO 16 |
| Eyestalk LED data | GPIO 4 |

Before powering up:

- The sensors run on 5V. Each PW output needs a voltage divider (10k/20k) or it can damage the ESP32.
- Tie BW of each sensor to 5V so the daisy chain passes a pulse on TX.
- All grounds are connected together.
- Set the step-down converter to 5.0V before connecting anything. Never power the 5V pin and USB at the same time.
- Set the current limit on both motor drivers, and never disconnect a motor while powered.

## Project structure

```
Dalek_new/
  include/
    config.h             Pin assignments, thresholds, settings
  src/
    main.cpp             Firmware, including the web interface
  images/                Wiring diagram
  platformio.ini         Build config and libraries
  secrets-example.ini    Template for secrets.ini
  secrets.ini            Your passwords, NOT committed to git
```

## Setup

### 1. Prerequisites

- [VS Code](https://code.visualstudio.com/) or [VSCodium](https://vscodium.com/)
- [PlatformIO IDE extension](https://platformio.org/install/ide?install=vscode)

### 2. Clone and open

```bash
git clone https://github.com/dystechnic/Dalek_new.git
```

Open the `Dalek_new` folder. PlatformIO activates automatically.

### 3. Create `secrets.ini`

Copy `secrets-example.ini` to `secrets.ini` (next to `platformio.ini`) and fill in your own values. The build stops with an error if `WEB_PASSWORD` or `OTA_PASSWORD_HASH` is missing.

`OTA_PASSWORD_HASH` is the MD5 hash of your OTA password. Calculate it locally, not on a website.

Windows (PowerShell):

```powershell
$b = [Text.Encoding]::UTF8.GetBytes("your-ota-password")
-join ([Security.Cryptography.MD5]::Create().ComputeHash($b) | % { $_.ToString("x2") })
```

Linux: `printf '%s' 'your-ota-password' | md5sum`

macOS: `md5 -s 'your-ota-password'`

### 4. Upload firmware (USB)

Connect the ESP32 via micro-USB, then click **Build** and **Upload** in the PlatformIO toolbar. No filesystem upload is needed.

### 5. Open the web interface

Open the Serial Monitor and press **EN** on the ESP32. The boot log prints the IP address (requires `DEBUG`, see below). Browse to that address and log in with user `dalek` and your `WEB_PASSWORD`.

The connection is plain HTTP. Use it on your local network only and do not port-forward it.

### 6. Later updates over WiFi (OTA)

After the first USB upload, uncomment the three OTA lines in `secrets.ini`, fill in the IP address and your OTA password (not the hash), and click **Upload**. Comment them out to upload over USB again.

## Driving behaviour

| Sensors blocked | Action |
|---|---|
| None | Drive forward |
| Right (with or without centre) | Pivot left |
| Left (with or without centre) | Pivot right |
| Centre only, or left and right | Reverse, then pivot to the most open side |
| All three | Same manoeuvre, at most `ESCAPE_MAX_TRIES` times, then stop |
| Sensor fault (no readings) | Stop, web page shows `STORING` |

There is no rear sensor, so watch out for stairs and people when it reverses.

Thresholds, speeds and manoeuvre times are set in `include/config.h`.

## Testing

Test with the wheels off the ground after any change to motors or sensors.

## Debugging

Debug output is controlled by `#define DEBUG` in `include/config.h`. Comment it out to disable all serial output.

## Libraries

Installed automatically by PlatformIO:

- [FastLED](https://github.com/FastLED/FastLED)
- [DFRobotDFPlayerMini](https://github.com/DFRobot/DFRobotDFPlayerMini)
- [FastAccelStepper](https://github.com/gin66/FastAccelStepper)