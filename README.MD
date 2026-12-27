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

Wiring

Dalek wiring diagram

Signal	ESP32 pin
Sensor trigger (RX of right sensor)	GPIO 32
Sensor PW right / centre / left	GPIO 34 / 35 / 33
Left motor STEP / DIR	GPIO 25 / 26
Right motor STEP / DIR	GPIO 27 / 14
DFPlayer TX to ESP32	GPIO 17
DFPlayer RX from ESP32 (via 1k)	GPIO 16
Eyestalk LED data	GPIO 4

Before powering up:

The sensors run on 5V. Each PW output needs a voltage divider (10k/20k) or it can damage the ESP32.
Tie BW of each sensor to 5V so the daisy chain passes a pulse on TX.
All grounds are connected together.
Set the step-down converter to 5.0V before connecting anything. Never power the 5V pin and USB at the same time.
Set the current limit on both motor drivers, and never disconnect a motor while powered.
Project structure
Dalek_new/
  include/
    config.h             Pin assignments, thresholds, settings
  src/
    main.cpp             Firmware, including the web interface
  images/                Wiring diagram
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

Display stand

The DISPLAYSTAND button switches between two modes. The firmware always starts in the display stand.

	Display stand	Driving mode
Motors	Locked	Controlled with the MOTOREN button
Sound and eye	Work	Work
Sensors	"Stay away" and "Exterminate"	Drive and react (motors on)

The software lock is not a replacement for the hardware switch on the motor drivers. Keep that switch off and chock the wheels when the Dalek stands on a raised surface.

Sounds

Copy the folder 10 to the root of the microSD card (FAT32).

When	File	Text
Visitor <= 30 cm	10/001.mp3	Exterminate! Exterminate!
Visitor <= 30 cm	10/011.mp3	Ex, ter, min, ate!
Visitor <= 30 cm	10/012.mp3	You will be exterminated!
Visitor <= 30 cm	10/013.mp3	Target acquired. Exterminate!
Visitor <= 50 cm	10/004.mp3	Stay away! Stay away!
Visitor <= 50 cm	10/014.mp3	Keep your distance, human!
Visitor <= 50 cm	10/015.mp3	Do not touch the Dalek!
Visitor <= 50 cm	10/016.mp3	Move away! You are too close!
Sigh, 2 min (and boot)	10/003.mp3	Sigh. Nothing to do.
Sigh, 2 min (and boot)	10/017.mp3	Where did all the humans go?
Sigh, 2 min (and boot)	10/018.mp3	Waiting. Still waiting.
Mumble, 5 min	10/010.mp3	I am so very bored.
Mumble, 5 min	10/019.mp3	Nobody to destroy. A typical Tuesday.
Mumble, 5 min	10/020.mp3	I was built to conquer. Not to decorate a bar.
Self test, 10 min	10/021.mp3	Self test. Weapon, functional. Plunger, functional. Friends, not found.
Self test, 10 min	10/022.mp3	Running diagnostics. Boredom level, critical.
Self test, 10 min	10/023.mp3	Scanning for enemies. I found one peanut.
Drill, 15 min	10/024.mp3	Exter. No. Ex, ter, min, ate. Better.
Drill, 15 min	10/025.mp3	Practice mode. Exterminate the empty glass!
Drill, 15 min	10/026.mp3	I obey. But nobody gives me orders.
Fall asleep, 20 min	10/027.mp3	Entering sleep mode.
Snore	10/028.mp3	(snore)
Snore	10/029.mp3	(snore)
Wake up	10/030.mp3	I was not asleep! Daleks never sleep!
Wake up	10/031.mp3	Alert! Alert! Intruder detected!
Wake up	10/032.mp3	What? Who? Exterminate!
Testing

Test with the wheels off the ground after any change to motors or sensors.

Debugging

Debug output is controlled by #define DEBUG in include/config.h. Comment it out to disable all serial output.

Libraries

Installed automatically by PlatformIO:

FastLED
DFRobotDFPlayerMini
FastAccelStepper