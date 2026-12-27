NSD-Dalek — ESP32 unified firmware

Note: This firmware was vibe-coded with the assistance of Claude (Anthropic). The original four-Arduino design was rewritten, consolidated, and iteratively improved. Use it as a starting point, not gospel.

If something catches fire, a Dalek goes rogue, or your cat gets exterminated — that is entirely your problem. We have already moved on to other projects and accept absolutely no responsibility whatsoever.

None.

Good day.

Dalek_new consolidates the original four-Arduino design (ESP-01, Mega, Pro Mini, Nano) into a single ESP32-WROOM-32U on a DevKitC V4 board.

Hardware
Component	Details
Microcontroller	ESP32-WROOM-32U on DevKitC V4
Motors	2× NEMA17 via Big Easy Driver
Sensors	3× Maxbotix EZ1 ultrasonic (daisy-chained)
Sound	DFPlayer Mini + speaker
LED	WS2811 (eyestalk)
Antenna	External FPC 2.4GHz via U.FL connector

See include/config.h for all pin assignments.

Project structure
Dalek_new/
  include/
    config.h             Pin assignments, thresholds, settings
  src/
    main.cpp             Firmware, including the web interface
  Schematics/            Wiring diagrams
  platformio.ini         Build config and libraries
  secrets-example.ini    Template for secrets.ini
  secrets.ini            Your passwords, NOT committed to git
Setup
1. Prerequisites
VS Code or VSCodium
PlatformIO IDE extension
2. Clone and open
bash
git clone https://github.com/dystechnic/Dalek_new.git

Open the Dalek_new folder. PlatformIO activates automatically.

3. Create secrets.ini

Copy secrets-example.ini to secrets.ini (next to platformio.ini) and fill in your own values. The build stops with an error if WEB_PASSWORD or OTA_PASSWORD_HASH is missing.

OTA_PASSWORD_HASH is the MD5 hash of your OTA password. Calculate it locally, not on a website.

Windows (PowerShell):

powershell
$b = [Text.Encoding]::UTF8.GetBytes("your-ota-password")
-join ([Security.Cryptography.MD5]::Create().ComputeHash($b) | % { $_.ToString("x2") })

Linux: printf '%s' 'your-ota-password' | md5sum

macOS: md5 -s 'your-ota-password'

4. Upload firmware (USB)

Connect the ESP32 via micro-USB, then click Build and Upload in the PlatformIO toolbar. No filesystem upload is needed.

5. Open the web interface

Open the Serial Monitor and press EN on the ESP32. The boot log prints the IP address (requires DEBUG, see below). Browse to that address and log in with user dalek and your WEB_PASSWORD.

The connection is plain HTTP. Use it on your local network only and do not port-forward it.

6. Later updates over WiFi (OTA)

After the first USB upload, uncomment the three OTA lines in secrets.ini, fill in the IP address and your OTA password (not the hash), and click Upload. Comment them out to upload over USB again.

Driving behaviour
Sensors blocked	Action
None	Drive forward
Right (with or without centre)	Pivot left
Left (with or without centre)	Pivot right
Centre only, or left and right	Reverse, then pivot to the most open side
All three	Same manoeuvre, at most ESCAPE_MAX_TRIES times, then stop
Sensor fault (no readings)	Stop, web page shows STORING

There is no rear sensor, so watch out for stairs and people when it reverses.

Thresholds, speeds and manoeuvre times are set in include/config.h.

Testing

Test with the wheels off the ground after any change to motors or sensors.

Debugging

Debug output is controlled by #define DEBUG in include/config.h. Comment it out to disable all serial output.

Libraries

Installed automatically by PlatformIO:

FastLED
DFRobotDFPlayerMini
FastAccelStepper