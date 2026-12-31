// =============================================================
//  main.cpp  -  Dalek ESP32 unified firmware - V0.67
//
//  Consolidates four separate Arduinos into one ESP32:
//    - dalek_WiFi.ino   (ESP-01)    -> WiFiServer + web UI
//    - dalek_main.ino   (Mega)      -> Ultrasonic sensors
//    - dalek_dome.ino   (Pro Mini)  -> FastLED + DFPlayer
//    - dalek_motors.ino (Nano)      -> stepper motors
//
//  Architecture:
//    Core 0 (motorTask)  - stepper run loop + sensor polling
//    Core 1 (Arduino)    - WiFi server + LED + sound (setup/loop)
//
//  Optimisations vs first version:
//    1. FastAccelStepper  - uses ESP32 RMT hardware peripheral for
//       step pulses; stepper timing is interrupt-driven and never
//       misses a step regardless of what else is running.
//    2. Non-blocking dome events  - doStayAway / doExterminate /
//       doBored use millis() state machines instead of delay(),
//       so the web server stays responsive during sound/light events.
//    3. Sensor PWM capture via interrupts - all three Maxbotix PW
//       outputs are measured concurrently after one shared trigger,
//       so one sensor cannot make another pulse get missed.
//    4. WiFi credentials in secrets.ini  - never in source code.
//    5. Motor direction invert flags  - configurable in config.h
//       without rewiring.
// =============================================================

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <FastLED.h>
#include <Preferences.h>
#include <FastAccelStepper.h>
#include <DFRobotDFPlayerMini.h>
#include <ArduinoOTA.h>
#include "esp_task_wdt.h"
#include "esp_system.h"
#include "config.h"

static constexpr const char* FIRMWARE_VERSION = "V0.67";

// V0.52 WiFi/OTA state
static bool otaStarted = false;
static unsigned long lastWifiAttempt = 0;
static wl_status_t lastWifiStatus = WL_IDLE_STATUS;

// =============================================================
//  SHARED STATE
//  Written by Core 1 web handler or Core 1 dome logic,
//  read by Core 0 motor task (and vice-versa for sensor values).
//  Protected by a FreeRTOS spinlock (portMUX).
// =============================================================

portMUX_TYPE cmdMux = portMUX_INITIALIZER_UNLOCKED;

// Motor commands
//   1=forward  2=stop  3=turn left  4=turn right  5=reverse
//   6=disable movement  7=enable movement
volatile int  motorCmd     = 2;
volatile bool motorRunning = false;

// Dome/sound commands
//   10=normal  11=stay away  12=exterminate
//   14=sound off  15=sound on  16=vol up  17=vol down
//   18=display on  19=display off
volatile int  domeCmd = 10;

// Sensor readings (written Core 0, read Core 1 for web display)
volatile long rightCM = 999, centerCM = 999, leftCM = 999;

// Mode flags (written Core 1, read both cores)
volatile bool displayMode  = true;  // true = display stand: driving locked
volatile bool soundEnabled = true;
volatile int  volume       = DEFAULT_VOLUME;

// =============================================================
//  HARDWARE OBJECTS
// =============================================================

// FastAccelStepper - uses RMT peripheral; no manual run() needed
FastAccelStepperEngine stepperEngine = FastAccelStepperEngine();
FastAccelStepper* leftStepper  = nullptr;
FastAccelStepper* rightStepper = nullptr;

// DFPlayer on hardware Serial2
DFRobotDFPlayerMini mp3;
volatile bool dfplayerAvailable = false;

// Current DFPlayer playback state for the web interface.
static volatile bool mp3Playing = false;
static volatile int mp3CurrentTrack = 0;
static volatile int mp3LastEventType = -1;
static volatile int mp3LastEventValue = 0;

// FastLED
CRGB leds[NUM_LEDS];

// Web server on port 80
WebServer server(80);
Preferences prefs;          // settings kept in flash


// =============================================================
//  SAFE COMMAND SETTERS  (callable from any core)
// =============================================================

void setMotorCmd(int cmd) {
    portENTER_CRITICAL(&cmdMux);
    motorCmd = cmd;
    portEXIT_CRITICAL(&cmdMux);
}

void setDomeCmd(int cmd) {
    portENTER_CRITICAL(&cmdMux);
    domeCmd = cmd;
    portEXIT_CRITICAL(&cmdMux);
}

// =============================================================
//  CORE 0 TASK  -  sensors + steppers
//
//  FastAccelStepper generates step pulses via the RMT peripheral
//  in the background, so this task only needs to call move/stop
//  when the command changes. Sensor reads use the MaxBotix
//  sequential RX->TX chain: one trigger starts the right sensor,
//  then its TX output triggers center, and center TX triggers left.
//  The three PW pulse widths are captured by interrupts while the
//  sequence completes.
// =============================================================

struct SensorFilter {
    long samples[3] = {SONIC_MAX_CM, SONIC_MAX_CM, SONIC_MAX_CM};
    uint8_t count = 0;
    uint8_t index = 0;
    long lastValid = SONIC_MAX_CM;
    uint8_t misses = 0;
};

static SensorFilter filterRight, filterCenter, filterLeft;

// Maxbotix LV-MaxSonar-EZ1 PWM output: 147 microseconds per inch.
static constexpr float SONIC_US_PER_INCH = 147.0f;
static constexpr float SONIC_CM_PER_US   = 2.54f / SONIC_US_PER_INCH;

// Interrupt-captured pulse widths for the three Maxbotix PWM outputs.
static volatile uint32_t sensorStartRight = 0;
static volatile uint32_t sensorStartCenter = 0;
static volatile uint32_t sensorStartLeft = 0;
static volatile uint32_t sensorPulseRight = 0;
static volatile uint32_t sensorPulseCenter = 0;
static volatile uint32_t sensorPulseLeft = 0;
static volatile bool sensorPulseReadyRight = false;
static volatile bool sensorPulseReadyCenter = false;
static volatile bool sensorPulseReadyLeft = false;

static void IRAM_ATTR sensorRightISR() {
    uint32_t now = micros();
    if (digitalRead(PIN_SONIC_RIGHT)) {
        sensorStartRight = now;
    } else if (sensorStartRight != 0) {
        sensorPulseRight = now - sensorStartRight;
        sensorPulseReadyRight = true;
    }
}

static void IRAM_ATTR sensorCenterISR() {
    uint32_t now = micros();
    if (digitalRead(PIN_SONIC_CENTER)) {
        sensorStartCenter = now;
    } else if (sensorStartCenter != 0) {
        sensorPulseCenter = now - sensorStartCenter;
        sensorPulseReadyCenter = true;
    }
}

static void IRAM_ATTR sensorLeftISR() {
    uint32_t now = micros();
    if (digitalRead(PIN_SONIC_LEFT)) {
        sensorStartLeft = now;
    } else if (sensorStartLeft != 0) {
        sensorPulseLeft = now - sensorStartLeft;
        sensorPulseReadyLeft = true;
    }
}

static long median3(long a, long b, long c) {
    if (a > b) { long t=a; a=b; b=t; }
    if (b > c) { long t=b; b=c; c=t; }
    if (a > b) { long t=a; a=b; b=t; }
    return b;
}

static long filterSensor(SensorFilter& f, uint32_t pulseUs) {
    // No valid pulse: bridge a few misses, then report a fault (0).
    if (pulseUs == 0) {
        if (f.misses < SONIC_MAX_MISSES) f.misses++;
        if (f.misses < SONIC_MAX_MISSES) return f.lastValid;
        f.count = 0;   // drop stale samples
        f.index = 0;
        return 0;
    }
    f.misses = 0;

    long cm = lroundf((float)pulseUs * SONIC_CM_PER_US);
    if (cm < 1) cm = 1;
    if (cm > SONIC_MAX_CM) cm = SONIC_MAX_CM;

    f.lastValid = cm;
    f.samples[f.index] = cm;
    f.index = (f.index + 1) % 3;
    if (f.count < 3) f.count++;

    if (f.count == 1) return f.samples[0];
    if (f.count == 2) return (f.samples[0] + f.samples[1]) / 2;
    return median3(f.samples[0], f.samples[1], f.samples[2]);
}

// Non-blocking MaxBotix sequential-chain sensor state machine.
// One external trigger starts the right sensor; TX->RX then cascades
// to center and left. ISRs capture the PW pulse from each sensor.
struct SensorSequence {
    bool active = false;
    unsigned long startedAt = 0;
};

static SensorSequence sensorSequence;
static unsigned long lastSensorSequence = 0;

// Forward declaration for the sensor sequence completion handler.
void sensorAction();
static constexpr unsigned long SENSOR_SEQUENCE_PERIOD_MS = 250UL;
static constexpr unsigned long SENSOR_SEQUENCE_TIMEOUT_MS = 220UL;

static void resetSensorCapture() {
    portENTER_CRITICAL(&cmdMux);
    sensorStartRight = 0;
    sensorStartCenter = 0;
    sensorStartLeft = 0;
    sensorPulseRight = 0;
    sensorPulseCenter = 0;
    sensorPulseLeft = 0;
    sensorPulseReadyRight = false;
    sensorPulseReadyCenter = false;
    sensorPulseReadyLeft = false;
    portEXIT_CRITICAL(&cmdMux);
}

static void startSensorSequence() {
    resetSensorCapture();

    digitalWrite(PIN_SONIC_TRIGGER, HIGH);
    delayMicroseconds(25);
    digitalWrite(PIN_SONIC_TRIGGER, LOW);

    sensorSequence.active = true;
    sensorSequence.startedAt = millis();
}

static void finishSensorSequence() {
    uint32_t rp = 0, cp = 0, lp = 0;
    bool rr = false, cr = false, lr = false;

    portENTER_CRITICAL(&cmdMux);
    rp = sensorPulseRight;
    cp = sensorPulseCenter;
    lp = sensorPulseLeft;
    rr = sensorPulseReadyRight;
    cr = sensorPulseReadyCenter;
    lr = sensorPulseReadyLeft;
    portEXIT_CRITICAL(&cmdMux);

    long r = filterSensor(filterRight, rr ? rp : 0);
    long c = filterSensor(filterCenter, cr ? cp : 0);
    long l = filterSensor(filterLeft, lr ? lp : 0);

    portENTER_CRITICAL(&cmdMux);
    rightCM = r;
    centerCM = c;
    leftCM = l;
    portEXIT_CRITICAL(&cmdMux);

    static unsigned long lastSensorLog = 0;
    if (millis() - lastSensorLog >= 5000UL) {
        lastSensorLog = millis();
        DBG("[US] R="); DBG(r); DBG(" C="); DBG(c); DBG(" L=");
        DBG(l);
        if (!rr || !cr || !lr) {
            DBG(" | miss:");
            if (!rr) DBG(" R");
            if (!cr) DBG(" C");
            if (!lr) DBG(" L");
        }
        DBGLN("");
    }

    sensorAction();
    sensorSequence.active = false;
    lastSensorSequence = millis();
}

static void updateSensorSequence() {
    const unsigned long now = millis();

    if (!sensorSequence.active) {
        if (now - lastSensorSequence >= SENSOR_SEQUENCE_PERIOD_MS) {
            startSensorSequence();
        }
        return;
    }

    bool rr, cr, lr;
    portENTER_CRITICAL(&cmdMux);
    rr = sensorPulseReadyRight;
    cr = sensorPulseReadyCenter;
    lr = sensorPulseReadyLeft;
    portEXIT_CRITICAL(&cmdMux);

    // Finish as soon as all three have arrived, or after the timeout so
    // one failed sensor can never stall the navigation loop.
    if ((rr && cr && lr) || (now - sensorSequence.startedAt >= SENSOR_SEQUENCE_TIMEOUT_MS)) {
        finishSensorSequence();
    }
}

// Sticky blocked/clear state with hysteresis: a side becomes "blocked" at
// SONIC_MIN_CM but doesn't clear again until it's SONIC_HYSTERESIS_CM
// further out, so a reading sitting right on the threshold doesn't flip
// the movement decision every cycle.
static inline void updateBlocked(bool &blocked, long distanceCM) {
    if (!blocked && distanceCM <= SONIC_MIN_CM) {
        blocked = true;
    } else if (blocked && distanceCM > SONIC_MIN_CM + SONIC_HYSTERESIS_CM) {
        blocked = false;
    }
}

// -- Driving decisions ----------------------------------------
// An escape is a timed manoeuvre: reverse, then pivot. It is
// non-blocking and ignores the distances until it is finished.
enum EscapeState { ESC_NONE, ESC_BACK, ESC_TURN };

static EscapeState escapeState = ESC_NONE;
static unsigned long escapeStart = 0;
static int escapeTurnCmd = 4;      // 3 = left, 4 = right
static int boxedTries = 0;         // escapes while fully boxed in

static void resetEscape() {
    escapeState = ESC_NONE;
    boxedTries = 0;
}

static void startEscape(int turnCmd) {
    escapeTurnCmd = turnCmd;
    escapeState = ESC_BACK;
    escapeStart = millis();
    setMotorCmd(5);
}

static void driveDecision(long r, long l, bool rBlocked, bool cBlocked, bool lBlocked) {
    if (escapeState == ESC_BACK) {
        if (millis() - escapeStart < ESCAPE_BACK_MS) return;
        escapeState = ESC_TURN;
        escapeStart = millis();
        setMotorCmd(escapeTurnCmd);
        return;
    }
    if (escapeState == ESC_TURN) {
        if (millis() - escapeStart < ESCAPE_TURN_MS) return;
        escapeState = ESC_NONE;    // done: judge the new situation
    }

    const int openSide = (r >= l) ? 4 : 3;

    if (!rBlocked && !cBlocked && !lBlocked) {
        boxedTries = 0;
        setMotorCmd(1);
    } else if (rBlocked && cBlocked && lBlocked) {
        // No rear sensor, so limit the number of attempts.
        if (boxedTries >= ESCAPE_MAX_TRIES) {
            setMotorCmd(2);
        } else {
            // Keep turning the same way on a retry.
            startEscape(boxedTries == 0 ? openSide : escapeTurnCmd);
            boxedTries++;
        }
    } else if (rBlocked && !lBlocked) {
        setMotorCmd(3);
    } else if (lBlocked && !rBlocked) {
        setMotorCmd(4);
    } else {
        // Centre only, or both sides: back off and turn away.
        startEscape(openSide);
    }
}

void sensorAction() {
    long r, c, l;
    bool running;
    portENTER_CRITICAL(&cmdMux);
    r = rightCM; c = centerCM; l = leftCM; running = motorRunning;
    const bool stand = displayMode;
    portEXIT_CRITICAL(&cmdMux);

    static bool midTriggered = false;
    static bool minTriggered = false;
    static bool rBlocked = false, cBlocked = false, lBlocked = false;

    updateBlocked(rBlocked, r);
    updateBlocked(cBlocked, c);
    updateBlocked(lBlocked, l);

    // Motors off while not in the display stand: stay quiet.
    if (!running && !stand) {
        resetEscape();
        return;
    }

    // 0 = sensor fault: never drive blind.
    if (r == 0 || c == 0 || l == 0) {
        resetEscape();
        setMotorCmd(2);
        return;
    }

    if (running && !stand) driveDecision(r, l, rBlocked, cBlocked, lBlocked);
    else resetEscape();

    // Re-arm the warnings only after the obstacle is really gone.
    const long nearest = min(r, min(c, l));
    if (nearest > SONIC_MID_CM + SONIC_HYSTERESIS_CM) midTriggered = false;
    if (!rBlocked && !cBlocked && !lBlocked) minTriggered = false;

    if (nearest <= SONIC_MID_CM && !midTriggered) {
        setDomeCmd(11);
        midTriggered = true;
    }
    if ((rBlocked || cBlocked || lBlocked) && !minTriggered) {
        setDomeCmd(12);
        minTriggered = true;
    }
}

void applyMotorCmd(bool force = false) {
    static int prevAppliedCmd = -1;
    int cmd;
    portENTER_CRITICAL(&cmdMux);
    cmd = motorCmd;
    portEXIT_CRITICAL(&cmdMux);

    if (!leftStepper || !rightStepper) return;
    if (!force && cmd == prevAppliedCmd) return;
    prevAppliedCmd = cmd;

    switch (cmd) {
        case 1:
            leftStepper->setSpeedInHz(MOTOR_MAX_SPEED);
            rightStepper->setSpeedInHz(MOTOR_MAX_SPEED);
            leftStepper->runForward();
            rightStepper->runForward();
            break;
        case 2:
            leftStepper->stopMove();
            rightStepper->stopMove();
            break;
        case 3:  // pivot left
            leftStepper->setSpeedInHz(MOTOR_TURN_SPEED);
            rightStepper->setSpeedInHz(MOTOR_TURN_SPEED);
            leftStepper->runBackward();
            rightStepper->runForward();
            break;
        case 4:  // pivot right
            leftStepper->setSpeedInHz(MOTOR_TURN_SPEED);
            rightStepper->setSpeedInHz(MOTOR_TURN_SPEED);
            leftStepper->runForward();
            rightStepper->runBackward();
            break;
        case 5:
            leftStepper->setSpeedInHz(MOTOR_MAX_SPEED / 2);
            rightStepper->setSpeedInHz(MOTOR_MAX_SPEED / 2);
            leftStepper->runBackward();
            rightStepper->runBackward();
            break;
        default:
            break;
    }
}

void motorTask(void* pvParameters) {
    esp_task_wdt_add(NULL);
    // FastAccelStepper init (must happen on the task that owns it)
    stepperEngine.init();

    leftStepper  = stepperEngine.stepperConnectToPin(PIN_LEFT_STEP);
    rightStepper = stepperEngine.stepperConnectToPin(PIN_RIGHT_STEP);

    if (leftStepper) {
        leftStepper->setDirectionPin(PIN_LEFT_DIR,  !INVERT_LEFT_MOTOR);
        leftStepper->setAcceleration(MOTOR_ACCEL);
        leftStepper->setSpeedInHz(MOTOR_MAX_SPEED);
    }
    if (rightStepper) {
        rightStepper->setDirectionPin(PIN_RIGHT_DIR, !INVERT_RIGHT_MOTOR);
        rightStepper->setAcceleration(MOTOR_ACCEL);
        rightStepper->setSpeedInHz(MOTOR_MAX_SPEED);
    }

    bool wasRunning = false;

    for (;;) {
        updateSensorSequence();

        bool mr;
        portENTER_CRITICAL(&cmdMux);
        mr = motorRunning && !displayMode;   // hard lock
        portEXIT_CRITICAL(&cmdMux);
        if (mr) {
            applyMotorCmd(wasRunning == false);
        } else if (wasRunning) {
            // Only issue the stop command on the running -> stopped transition.
            setMotorCmd(2);
            applyMotorCmd(true);
        }
        wasRunning = mr;

        esp_task_wdt_reset();

        // FastAccelStepper handles pulses via RMT interrupt - no run() needed.
        // Yield to keep watchdog happy without a fixed 1 ms penalty.
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

// =============================================================
//  EYESTALK  (Core 1, non-blocking)
//
//  The eye shows one steady colour: the Dalek's mood. While he
//  says something it shows the colour of the message. Colour
//  changes are smooth. Only the boot sequence flashes.
//
//  Situation                      Eye colour      Tracks
//  Boot                           red/white/yellow 3,17,18
//  Rest (after speaking: 5 s fade) green          -
//  "Stay away" (<= 50 cm)         white           4,14,15,16
//  "Exterminate" (<= 30 cm)       red             1,11,12,13
//  Bored: sigh and mumble         purple          3,10,17-20
//  Bored: self test               cyan            21,22,23
//  Bored: weapon drill            orange          24,25,26
//  Asleep (snoring)               very dim blue   27,28,29
//  Woken up                       white           30,31,32
// =============================================================
enum DomeState { DOME_IDLE, DOME_BOOT };

static DomeState domeState = DOME_BOOT;
static unsigned long domeStateStart = 0;

static const CRGB EYE_REST(0, EYE_REST_LEVEL, 0);
static const CRGB EYE_BORED(90, 0, 160);
static const CRGB EYE_ASLEEP(0, 0, 30);
static const CRGB EYE_STAY_AWAY(255, 255, 255);
static const CRGB EYE_EXTERMINATE(255, 0, 0);
static const CRGB EYE_SELFTEST(0, 200, 255);
static const CRGB EYE_DRILL(255, 90, 0);

static CRGB moodColor = EYE_REST;
static CRGB talkColor = EYE_REST;
static CRGB fadeFrom = EYE_REST;
static unsigned long fadeStart = 0;
static bool fading = false;
static const char* talkName = "Rust";   // shown on the web page
static bool talking = false;
static unsigned long talkStart = 0;

// 0 = hold the colour, then jump to the new one (very few messages).
// 1 = smooth fade (needs a clean data signal to the LED).
#ifndef EYE_SMOOTH
  #define EYE_SMOOTH 0
#endif

// Send a colour to the eye. neopixelWrite() puts all 24 bits in the
// RMT hardware at once, so WiFi and sensor interrupts cannot distort
// them. It only sends on a change, plus a refresh every second.
// The LED is wired as RGB, neopixelWrite() sends GRB: swap r and g.
static void showEye(uint8_t r, uint8_t g, uint8_t b) {
    static uint32_t last = 0xFFFFFFFF;
    static unsigned long lastSent = 0;
    const uint32_t value = ((uint32_t)r << 16) | ((uint32_t)g << 8) | b;
    if (value == last && millis() - lastSent < 1000UL) return;
    last = value;
    lastSent = millis();
    neopixelWrite(PIN_LED_DATA, g, r, b);
    delayMicroseconds(350);                  // latch, then repeat once
    neopixelWrite(PIN_LED_DATA, g, r, b);
}

static void setMood(const CRGB &color) { moodColor = color; }

// Show the colour of a message until the sound has finished.
static void speak(const CRGB &color, const char* name) {
    talkColor = color;
    talkName = name;
    fading = false;
    talking = true;
    talkStart = millis();
}

static uint8_t approach(uint8_t from, uint8_t to) {
    int diff = (int)to - (int)from;
    int step = diff / 6;
    if (step == 0 && diff != 0) step = (diff > 0) ? 1 : -1;
    return from + step;
}

// Dome lamps (via TIP120): flicker while a sound is being spoken.
static void updateDomeLights(unsigned long now) {
    static unsigned long nextStep = 0;
    static bool on = false;
    if (!(talking && mp3Playing)) {
        on = false;
    } else if (now >= nextStep) {
        on = !on;
        nextStep = now + random(60, 160);
    }
    digitalWrite(PIN_DOME_LIGHTS, on ? HIGH : LOW);
}

// Call every loop(). Returns true only while the boot sequence runs.
bool updateDomeFSM() {
    const unsigned long now = millis();

    if (domeState == DOME_BOOT) {
        static const CRGB bootColors[] = { CRGB(255,0,0), CRGB(255,255,255), CRGB(255,200,0) };
        static int shown = -1;
        if (now - domeStateStart >= BOOT_DELAY_MS) {
            domeState = DOME_IDLE;
            return false;
        }
        int phase = (now - domeStateStart) / BOOT_FLASH_MS;
        if (phase != shown) {
            shown = phase;
            leds[0] = bootColors[phase % 3];
        }
        showEye(leds[0].r, leds[0].g, leds[0].b);
        return true;
    }

    updateDomeLights(now);

    // Talking ends with the sound (at least 1 s, at most 10 s).
    if (talking && ((now - talkStart >= 1000UL && !mp3Playing) || now - talkStart >= 10000UL)) {
        talking = false;
        fading = true;             // slowly back to the resting colour
        fadeStart = now;
        fadeFrom = leds[0];
    }

    static unsigned long lastStep = 0;
    static uint8_t r = 0, g = 0, b = 0;
    if (now - lastStep >= 20UL) {
        lastStep = now;
#if EYE_SMOOTH
        if (fading && now - fadeStart < EYE_RETURN_MS) {
            const long t = now - fadeStart;
            r = fadeFrom.r + (long)(moodColor.r - fadeFrom.r) * t / (long)EYE_RETURN_MS;
            g = fadeFrom.g + (long)(moodColor.g - fadeFrom.g) * t / (long)EYE_RETURN_MS;
            b = fadeFrom.b + (long)(moodColor.b - fadeFrom.b) * t / (long)EYE_RETURN_MS;
        } else {
            fading = false;
            if (talking) {
                r = talkColor.r; g = talkColor.g; b = talkColor.b;
            } else {
                r = approach(r, moodColor.r);
                g = approach(g, moodColor.g);
                b = approach(b, moodColor.b);
            }
        }
#else
        if (fading && now - fadeStart >= EYE_RETURN_MS) fading = false;
        const CRGB &target = talking ? talkColor : (fading ? fadeFrom : moodColor);
        r = target.r; g = target.g; b = target.b;
#endif
        leds[0] = CRGB(r, g, b);
        showEye(r, g, b);
    }
    return false;
}

// Some DFPlayer modules drop a command that follows too quickly.
static void setPlayerVolume(int level) {
    mp3.volume(level);
    delay(60);
}

void changeVolume(int delta) {
    bool available;
    portENTER_CRITICAL(&cmdMux);
    volume = constrain(volume + delta, 0, 30);
    available = dfplayerAvailable;
    portEXIT_CRITICAL(&cmdMux);
    prefs.putInt("volume", volume);      // survives a reboot
    if (available) {
        setPlayerVolume(volume);
        // Check what the module itself reports.
        const int actual = mp3.readVolume();
        DBG("[MP3] volume gevraagd "); DBG(volume);
        DBG(", module meldt "); DBGLN(actual);
    }
}

// -- Sound variants: one is picked at random, never twice in a row
struct SoundSet { uint8_t count; uint8_t tracks[4]; uint8_t last; };

static SoundSet sndExterminate = { 4, { SND_EXTERMINATE, 11, 12, 13 }, 255 };
static SoundSet sndStayAway    = { 4, { SND_STAY_AWAY, 14, 15, 16 }, 255 };
static SoundSet sndSigh        = { 3, { SND_MOAN, 17, 18 }, 255 };
static SoundSet sndMumble      = { 3, { SND_REALLY_BORED, 19, 20 }, 255 };
static SoundSet sndSelfTest    = { 3, { 21, 22, 23 }, 255 };
static SoundSet sndPractice    = { 3, { 24, 25, 26 }, 255 };
static SoundSet sndFallAsleep  = { 1, { 27 }, 255 };
static SoundSet sndSnore       = { 2, { 28, 29 }, 255 };
static SoundSet sndWake        = { 3, { 30, 31, 32 }, 255 };

void playSound(int track);

static bool inSet(const SoundSet &set, int track) {
    for (uint8_t i = 0; i < set.count; i++) if (set.tracks[i] == track) return true;
    return false;
}

static CRGB colorForTrack(int track) {
    if (inSet(sndExterminate, track)) return EYE_EXTERMINATE;
    if (inSet(sndSelfTest, track))    return EYE_SELFTEST;
    if (inSet(sndPractice, track))    return EYE_DRILL;
    if (inSet(sndSigh, track) || inSet(sndMumble, track)) return EYE_BORED;
    return EYE_STAY_AWAY;
}

static void playRandom(SoundSet &set) {
    uint8_t i = random(set.count);
    if (set.count > 1 && i == set.last) i = (i + 1) % set.count;
    set.last = i;
    playSound(set.tracks[i]);
}

// Every sound sets its own volume, so a loud one never "sticks".
void playSound(int track) {
    bool se, available;
    portENTER_CRITICAL(&cmdMux);
    se = soundEnabled;
    available = dfplayerAvailable;
    portEXIT_CRITICAL(&cmdMux);

    if (!se || !available) return;
    if (track < 1 || track > 255) return;

    bool snore = false;
    for (uint8_t i = 0; i < sndSnore.count; i++) snore |= (track == sndSnore.tracks[i]);
    setPlayerVolume(snore ? volume / 2 : volume);
    mp3.playFolder(SND_FOLDER, track);

    portENTER_CRITICAL(&cmdMux);
    mp3Playing = true;
    mp3CurrentTrack = track;
    mp3LastEventType = -1;
    mp3LastEventValue = 0;
    portEXIT_CRITICAL(&cmdMux);

    DBG("[MP3] play folder "); DBG(SND_FOLDER);
    DBG(" track "); DBGLN(track);
}

void stopSound() {
    bool available;
    portENTER_CRITICAL(&cmdMux);
    available = dfplayerAvailable;
    portEXIT_CRITICAL(&cmdMux);

    if (!available) return;

    mp3.stop();

    portENTER_CRITICAL(&cmdMux);
    mp3Playing = false;
    mp3CurrentTrack = 0;
    portEXIT_CRITICAL(&cmdMux);

    DBGLN("[MP3] stop");
}

void processDFPlayerEvents() {
    bool available;
    portENTER_CRITICAL(&cmdMux);
    available = dfplayerAvailable;
    portEXIT_CRITICAL(&cmdMux);

    if (!available) return;

    while (mp3.available()) {
        uint8_t type = mp3.readType();
        int value = mp3.read();

        portENTER_CRITICAL(&cmdMux);
        mp3LastEventType = type;
        mp3LastEventValue = value;
        portEXIT_CRITICAL(&cmdMux);

        if (type == DFPlayerPlayFinished) {
            portENTER_CRITICAL(&cmdMux);
            mp3Playing = false;
            mp3CurrentTrack = 0;
            portEXIT_CRITICAL(&cmdMux);

            DBG("[MP3] finished track "); DBGLN(value);
        } else if (type == DFPlayerError) {
            portENTER_CRITICAL(&cmdMux);
            mp3Playing = false;
            mp3CurrentTrack = 0;
            portEXIT_CRITICAL(&cmdMux);

            DBG("[MP3] error code "); DBGLN(value);
        }
    }
}

// =============================================================
//  DOME COMMAND PROCESSOR  (Core 1, called from loop)
// =============================================================

// -- Boredom: stages while nobody comes near ------------------
static unsigned long lastActivity = 0;
static unsigned long lastSnore = 0;
static uint8_t boredStage = 0;
static bool asleep = false;

static void resetBoredom() {
    lastActivity = millis();
    boredStage = 0;
    asleep = false;
    setMood(EYE_REST);
}

static void updateBoredom() {
    static const unsigned long STAGE_MS[] = {
        BORED_SIGH_MS, BORED_MUMBLE_MS, BORED_SELFTEST_MS,
        BORED_PRACTICE_MS, BORED_SLEEP_MS
    };
    const unsigned long now = millis();

    if (asleep) {
        if (now - lastSnore >= SNORE_INTERVAL_MS) { playRandom(sndSnore); lastSnore = now; }
        return;
    }
    if (talking || boredStage >= 5) return;
    if (now - lastActivity < STAGE_MS[boredStage]) return;

    switch (boredStage++) {
        case 0:
        case 1:
            playRandom(boredStage == 1 ? sndSigh : sndMumble);
            speak(EYE_BORED, boredStage == 1 ? "Zuchten" : "Mopperen");
            break;
        case 2: playRandom(sndSelfTest); speak(EYE_SELFTEST, "Zelftest"); break;
        case 3: playRandom(sndPractice); speak(EYE_DRILL, "Wapenoefening");    break;
        default:
            playRandom(sndFallAsleep);
            setMood(EYE_ASLEEP);
            asleep = true;
            lastSnore = now;
            break;
    }
}

// A visitor: wake up if asleep, otherwise the normal warning.
static void visitorEvent(const CRGB &color, SoundSet &set) {
    if (asleep) {
        playRandom(sndWake);
        speak(EYE_STAY_AWAY, "Wakker geschrokken");
    } else {
        playRandom(set);
        speak(color, &set == &sndExterminate ? "Exterminate" : "Stay away");
    }
    resetBoredom();
}

void processDomeCmd(int& prevCmd)
{
    // Only idle animations may be interrupted by a new event
    bool busy = updateDomeFSM();

    int cmd;
    portENTER_CRITICAL(&cmdMux);
    cmd = domeCmd;
    portEXIT_CRITICAL(&cmdMux);

    if (busy || cmd == prevCmd) return;

    // Let him finish his sentence: ignore new warnings meanwhile.
    if (talking && (cmd == 11 || cmd == 12)) {
        setDomeCmd(10);
        prevCmd = 10;
        return;
    }

    switch (cmd) {
        case 10:
            DBGLN("Normal - Blue stalk");
            prevCmd = cmd;
            break;

        case 11:  // stay away
            DBGLN("Stay Away!!");
            visitorEvent(EYE_STAY_AWAY, sndStayAway);
            setDomeCmd(10);
            prevCmd = 10;
            break;

        case 12:  // exterminate
            DBGLN("Exterminate!!");
            visitorEvent(EYE_EXTERMINATE, sndExterminate);
            setDomeCmd(10);
            prevCmd = 10;
            break;

    }
}

// =============================================================
//  WEB SERVER  (Core 1)
// =============================================================

bool checkLogin() {
    if (server.authenticate(WEB_USER, WEB_PASSWORD)) return true;
    server.requestAuthentication();
    return false;
}

// Login + custom header (the header blocks cross-site requests).
bool checkToken() {
    if (!checkLogin()) return false;
    if (server.hasHeader("X-Token") && server.header("X-Token") == String(API_TOKEN)) {
        return true;
    }
    server.send(403, "text/plain", "Forbidden");
    return false;
}

// Rejects driving commands while in the display stand.
bool drivingLocked() {
    if (!displayMode) return false;
    server.send(409, "text/plain", "Displaystand: rijden geblokkeerd");
    return true;
}

// Main web interface stored in flash, not on the loopTask stack.
static const char WEB_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="nl">
<head>
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>DALEK COMMAND</title>
<style>
@import url('https://fonts.googleapis.com/css2?family=Orbitron:wght@500;600;700;800&family=Rajdhani:wght@500;600;700&display=swap');
:root{
  --bg:#050a07;
  --panel:#0a1410;
  --panel2:#0e1c16;
  --text:#c8ffe8;
  --muted:#72a890;
  --line:#214332;
  --on:#00ff88;
  --off:#ff3344;
  --warn:#ffc857;
  --blue:#4da6ff;
}
*{box-sizing:border-box}
body{
  background:radial-gradient(circle at top,#102018 0,#050a07 55%);
  color:var(--text);
  font-family:monospace;
  margin:0;
  padding:18px;
}
.wrap{max-width:900px;margin:0 auto}
h1{margin:6px 0 2px;font-family:'Orbitron','Rajdhani','Arial Narrow',sans-serif;font-size:34px;font-weight:800;letter-spacing:5px;text-align:center;text-transform:uppercase;text-shadow:0 0 10px rgba(0,255,136,.22)}
.subtitle{color:var(--muted);margin-bottom:18px;text-align:center;font-family:'Rajdhani','Arial Narrow',sans-serif;font-size:16px;letter-spacing:2px}
.grid{display:grid;grid-template-columns:repeat(3,1fr);gap:12px;margin-bottom:14px}
@media(max-width:700px){.grid{grid-template-columns:1fr}.sensor-grid{grid-template-columns:1fr!important}}
.card{
  background:rgba(10,20,16,.94);
  border:1px solid var(--line);
  border-radius:12px;
  padding:14px;
  box-shadow:0 0 20px rgba(0,0,0,.25);
}
.card h2{font-size:15px;margin:0 0 10px;color:var(--muted);font-weight:normal}
.state{
  font-size:24px;
  font-weight:bold;
  margin-bottom:10px;
  text-shadow:0 0 8px currentColor;
}
.state.on{color:var(--on)}
.state.off{color:var(--off)}
button{
  width:100%;
  border:1px solid var(--line);
  border-radius:9px;
  padding:12px 10px;
  margin-top:8px;
  background:#0b1712;
  color:var(--text);
  font-family:'Rajdhani','Arial Narrow',sans-serif;
  font-weight:600;
  font-size:18px;
  letter-spacing:1px;
  cursor:pointer;
  transition:.15s ease;
}
button:hover{filter:brightness(1.25);transform:translateY(-1px)}
button.active{border-color:var(--on);background:#06351f;color:#fff;box-shadow:0 0 12px rgba(0,255,136,.18)}
button.inactive{border-color:var(--off);background:#351016;color:#fff;box-shadow:0 0 12px rgba(255,51,68,.12)}
button:disabled{opacity:.45;cursor:not-allowed;transform:none}
.sensor-grid{display:grid;grid-template-columns:repeat(3,1fr);gap:10px}
.sensor{text-align:center;background:var(--panel2);border:1px solid var(--line);border-radius:10px;padding:12px}
.sensor .name{color:var(--muted);font-size:14px}
.sensor .dist{font-size:29px;font-weight:bold;margin:5px 0}
.sensor .dist.clear{color:var(--on)}
.sensor .dist.warn{color:var(--warn)}
.sensor .dist.blocked{color:var(--off)}
.sensor .state{font-size:13px;margin:0;text-shadow:none}
.sensor .state.clear{color:var(--on)}
.sensor .state.warn{color:var(--warn)}
.sensor .state.blocked{color:var(--off)}
.controls{display:grid;grid-template-columns:1fr 1fr;gap:12px}
@media(max-width:700px){.controls{grid-template-columns:1fr}}
.volume{display:flex;align-items:center;justify-content:center;gap:10px}
.volume button{width:58px;min-width:58px;height:48px;margin:0;display:flex;align-items:center;justify-content:center;font-family:Arial,sans-serif;font-size:30px;font-weight:400;line-height:1;padding:0}
.volume-symbol{position:relative;display:block;width:20px;height:20px}
.volume-minus::before{content:'';position:absolute;left:0;right:0;top:8px;height:3px;background:currentColor;border-radius:2px}
.volume-plus::before,.volume-plus::after{content:'';position:absolute;background:currentColor;border-radius:2px}
.volume-plus::before{left:0;right:0;top:8px;height:3px}
.volume-plus::after{top:0;bottom:0;left:8px;width:3px}
.volume-value{min-width:56px;text-align:center;font-family:'Orbitron',monospace;font-size:24px;font-weight:600}
.info{display:grid;grid-template-columns:repeat(2,1fr);gap:8px;font-size:14px}
@media(max-width:700px){.info{grid-template-columns:1fr}}
.info-row{display:flex;justify-content:space-between;border-bottom:1px solid #163124;padding:6px 0}
.label{color:var(--muted)}
#connection{font-weight:bold}
#connection.ok{color:var(--on)}
#connection.down{color:var(--off)}
#notice{min-height:22px;margin:12px 0;color:var(--muted);font-size:14px}
.mp3-now{font-family:'Orbitron',monospace;font-size:21px;color:var(--on);margin-bottom:5px}
.mp3-meta{color:var(--muted);font-size:14px;margin-bottom:12px}
.mp3-controls{display:grid;grid-template-columns:110px 1fr 1fr;gap:8px}
.mp3-controls input{width:100%;border:1px solid var(--line);border-radius:9px;background:#08120e;color:var(--text);font-family:'Orbitron',monospace;font-size:20px;text-align:center;padding:8px}
.mp3-controls button{margin:0}
.play-btn{border-color:var(--on)!important}
.estop{width:100%;margin:0 0 14px;padding:20px;font-size:22px;font-weight:800;letter-spacing:3px;background:#b00020!important;border-color:#ff3344!important;color:#fff}
.stop-btn{border-color:var(--off)!important}
.media-icon{display:inline-block;vertical-align:-2px;margin-right:9px;position:relative;width:0;height:0}
.media-play{border-top:9px solid transparent;border-bottom:9px solid transparent;border-left:14px solid currentColor}
.media-stop{width:15px;height:15px;border-radius:2px;background:currentColor;vertical-align:-2px}
.quick-title{margin-top:14px;color:var(--muted);font-size:12px;letter-spacing:2px}
.quick-grid{display:grid;grid-template-columns:repeat(4,1fr);gap:8px}
.quick-grid button{font-size:12px;margin-top:8px;padding:10px 6px}
.quick-grid button span{color:var(--muted);font-size:11px}
@media(max-width:700px){.mp3-controls{grid-template-columns:90px 1fr 1fr}.quick-grid{grid-template-columns:1fr 1fr}}
.footer{text-align:center;color:#537562;font-size:12px;margin:15px 0 5px}
</style>
</head>
<body>
<div class="wrap">
  <h1>!! EXTERMINATE !!</h1>
  <div class="subtitle">DALEK COMMAND &nbsp;|&nbsp; <span id="version">---</span></div>

  <button class="estop" onclick="cmd('/movement/off')">STOP MOTOREN</button>

  <div class="grid">
    <div class="card">
      <h2>DISPLAYSTAND</h2>
      <div id="displayState" class="state off">UIT</div>
      <button id="displayBtn" onclick="cmd('/display/toggle')">DISPLAY</button>
    </div>
    <div class="card">
      <h2>MOTOREN</h2>
      <div id="motorState" class="state off">GESTOPT</div>
      <button id="motorBtn" onclick="cmd('/movement/toggle')">MOTOREN</button>
    </div>
    <div class="card">
      <h2>GELUID</h2>
      <div id="soundState" class="state off">UIT</div>
      <button id="soundBtn" onclick="cmd('/sound/toggle')">GELUID</button>
    </div>
  </div>

  <div class="card" style="margin-bottom:14px">
    <h2>AFSTANDSSENSOREN</h2>
    <div class="sensor-grid">
      <div class="sensor">
        <div class="name">RECHTS</div>
        <div id="r" class="dist">---</div>
        <div id="rs" class="state">---</div>
      </div>
      <div class="sensor">
        <div class="name">MIDDEN</div>
        <div id="c" class="dist">---</div>
        <div id="cs" class="state">---</div>
      </div>
      <div class="sensor">
        <div class="name">LINKS</div>
        <div id="l" class="dist">---</div>
        <div id="ls" class="state">---</div>
      </div>
    </div>
  </div>

  <div class="controls">
    <div class="card">
      <h2>VOLUME</h2>
      <div class="volume">
        <button class="volume-btn" onclick="cmd('/volume/down')" aria-label="Volume lager"><span class="volume-symbol volume-minus"></span></button>
        <div id="v" class="volume-value">--</div>
        <button class="volume-btn" onclick="cmd('/volume/up')" aria-label="Volume hoger"><span class="volume-symbol volume-plus"></span></button>
      </div>
    </div>
    <div class="card">
      <h2>VERBINDING</h2>
      <div id="connection" class="down">OFFLINE</div>
      <div id="notice">Status wordt geladen...</div>
    </div>
  </div>

  <div class="card" style="margin-top:14px">
    <h2>GELUIDSPLAYER</h2>
    <div class="mp3-now" id="mp3Now">GEEN GELUID</div>
    <div class="mp3-meta" id="mp3Meta">DFPlayer: ---</div>
    <div class="mp3-controls">
      <input id="trackInput" type="number" min="1" max="255" value="1" aria-label="MP3 track">
      <button class="play-btn" onclick="playTrack()"><span class="media-icon media-play" aria-hidden="true"></span>AFSPELEN</button>
      <button class="stop-btn" onclick="cmd('/sound/stop')"><span class="media-icon media-stop" aria-hidden="true"></span>STOP</button>
    </div>
    <div class="quick-title">SNELKEUZE</div>
    <div class="quick-grid">
      <button onclick="playTrack(1)">EXTERMINATE<br><span>001</span></button>
      <button onclick="playTrack(3)">MOAN<br><span>003</span></button>
      <button onclick="playTrack(4)">STAY AWAY<br><span>004</span></button>
      <button onclick="playTrack(10)">REALLY BORED<br><span>010</span></button>
    </div>
  </div>

  <div class="card" style="margin-top:14px">
    <h2>SYSTEEM</h2>
    <div class="info">
      <div class="info-row"><span class="label">Routine</span><span id="routine">---</span></div>
      <div class="info-row"><span class="label">IP</span><span id="ip">---</span></div>
      <div class="info-row"><span class="label">WiFi RSSI</span><span id="rssi">---</span></div>
      <div class="info-row"><span class="label">Kanaal</span><span id="channel">---</span></div>
      <div class="info-row"><span class="label">DFPlayer</span><span id="dfplayer">---</span></div>
      <div class="info-row"><span class="label">Uptime</span><span id="uptime">---</span></div>
    </div>
  </div>

  <div class="footer">Automatische update elke 2 seconden</div>
</div>

<script>
const token='%%API_TOKEN%%';
const MIN_CM=30;
const MID_CM=50;
const MAX_CM=300;

function setState(id, on, onText, offText){
  const el=document.getElementById(id);
  el.textContent=on?onText:offText;
  el.className='state '+(on?'on':'off');
}

function setButton(id, on){
  const el=document.getElementById(id);
  el.className=on?'active':'inactive';
  el.textContent=on?'AAN':'UIT';
}

function sensor(id, stateId, value){
  const el=document.getElementById(id);
  const st=document.getElementById(stateId);
  if(value===0){
    el.textContent='---';
    el.className='dist blocked';
    st.textContent='STORING';
    st.className='state blocked';
  }else if(value>=MAX_CM){
    el.textContent='---';
    el.className='dist clear';
    st.textContent='VRIJ';
    st.className='state clear';
  }else{
    el.textContent=value+' cm';
    if(value<=MIN_CM){
      el.className='dist blocked';
      st.textContent='GEBLOKKEERD';
      st.className='state blocked';
    }else if(value<=MID_CM){
      el.className='dist warn';
      st.textContent='DICHTBIJ';
      st.className='state warn';
    }else{
      el.className='dist clear';
      st.textContent='VRIJ';
      st.className='state clear';
    }
  }
}

let noticeUntil=0;
function note(text, ms){
  noticeUntil=Date.now()+ms;
  document.getElementById('notice').textContent=text;
}

async function cmd(u){
  try{
    const r=await fetch(u,{headers:{'X-Token':token},cache:'no-store'});
    if(!r.ok) throw new Error((await r.text())||('HTTP '+r.status));
    note('Commando uitgevoerd',2000);
    await poll();
  }catch(e){
    note('Commando mislukt: '+e.message,6000);
  }
}

async function playTrack(track){
  const input=document.getElementById('trackInput');
  if(track===undefined) track=Number(input.value);
  if(!Number.isInteger(track) || track<1 || track>255){
    note('Track moet 1-255 zijn',4000);
    return;
  }
  input.value=track;
  await cmd('/sound/play?track='+encodeURIComponent(track));
}

async function poll(){
  try{
    const r=await fetch('/status',{cache:'no-store'});
    if(!r.ok) throw new Error('HTTP '+r.status);
    const d=await r.json();

    setState('displayState',d.display,'AAN','UIT');
    setState('motorState',d.motors,'RIJDEND','GESTOPT');
    setState('soundState',d.sound,'AAN','UIT');
    setButton('displayBtn',d.display);
    setButton('motorBtn',d.motors);
  const motorBtn=document.getElementById('motorBtn');
  motorBtn.disabled=d.display;
  if(d.display) motorBtn.textContent='GEBLOKKEERD';
    setButton('soundBtn',d.sound);

    sensor('r','rs',Number(d.right));
    sensor('c','cs',Number(d.center));
    sensor('l','ls',Number(d.left));

    document.getElementById('v').textContent=d.volume;
    document.getElementById('version').textContent=d.version;
    document.getElementById('routine').textContent=d.routine||'---';
    document.getElementById('ip').textContent=d.ip||'---';
    document.getElementById('rssi').textContent=d.wifi?d.rssi+' dBm':'---';
    document.getElementById('channel').textContent=d.wifi?d.channel:'---';
    document.getElementById('dfplayer').textContent=d.dfplayer?'OK':'NIET GEVONDEN';
    const mp3Now=document.getElementById('mp3Now');
    const mp3Meta=document.getElementById('mp3Meta');
    if(d.playing){
      mp3Now.textContent='SPEELT: MAP 10 / TRACK '+String(d.track).padStart(3,'0');
      mp3Meta.textContent=d.dfplayer?'DFPlayer: AFSPELEN':'DFPlayer: NIET GEVONDEN';
    }else{
      mp3Now.textContent='GEEN GELUID';
      mp3Meta.textContent=d.dfplayer?'DFPlayer: KLAAR':'DFPlayer: NIET GEVONDEN';
    }
    document.getElementById('uptime').textContent=Math.floor(d.uptime/60)+' min '+(d.uptime%60)+' s';

    const conn=document.getElementById('connection');
    conn.textContent=d.wifi?'ONLINE':'OFFLINE';
    conn.className=d.wifi?'ok':'down';
    if(Date.now()>noticeUntil) document.getElementById('notice').textContent='LIVE';
  }catch(e){
    document.getElementById('connection').textContent='OFFLINE';
    document.getElementById('connection').className='down';
    document.getElementById('notice').textContent='Geen verbinding met de Dalek';
  }
}

poll();
setInterval(poll,2000);
</script>
</body>
</html>)rawliteral";


void handleRoot() {
    if (!checkLogin()) return;
    String page = FPSTR(WEB_HTML);
    page.replace("%%API_TOKEN%%", API_TOKEN);
    server.send(200,"text/html",page);
}

static const char* currentRoutine() {
    if (domeState == DOME_BOOT) return "Opstarten";
    if (talking) return talkName;
    if (asleep) return "Slapen";
    if (motorRunning && !displayMode) return "Rijden";
    return "Rust";
}

void handleStatus() {
    if (!checkLogin()) return;
    bool dm,mr,se,df,playing;
    int vol,track;
    long r,c,l;
    portENTER_CRITICAL(&cmdMux);
    dm=displayMode; mr=motorRunning; se=soundEnabled; vol=volume;
    r=rightCM; c=centerCM; l=leftCM; df=dfplayerAvailable;
    playing=mp3Playing; track=mp3CurrentTrack;
    portEXIT_CRITICAL(&cmdMux);
    char json[640];
    bool wifi = (WiFi.status() == WL_CONNECTED);
    String ip = wifi ? WiFi.localIP().toString() : String();
    snprintf(json,sizeof(json),
        "{\"version\":\"%s\",\"display\":%s,\"motors\":%s,\"sound\":%s,\"dfplayer\":%s,\"playing\":%s,\"track\":%d,\"volume\":%d,\"right\":%ld,\"center\":%ld,\"left\":%ld,\"wifi\":%s,\"ip\":\"%s\",\"rssi\":%d,\"channel\":%d,\"uptime\":%lu,\"routine\":\"%s\"}",
        FIRMWARE_VERSION,dm?"true":"false",mr?"true":"false",se?"true":"false",df?"true":"false",
        playing?"true":"false",track,vol,r,c,l,wifi?"true":"false",ip.c_str(),
        wifi?(int)WiFi.RSSI():0,wifi?(int)WiFi.channel():0,millis()/1000UL,currentRoutine());
    server.send(200,"application/json",json);
}

void setupWebRoutes() {
    const char* headerKeys[] = {"X-Token"};
    server.collectHeaders(headerKeys, 1);
    server.on("/", handleRoot);
    server.on("/status", handleStatus);

    server.on("/display/toggle", [](){
        if(!checkToken()) return;
        // Entering or leaving the stand never starts the motors.
        portENTER_CRITICAL(&cmdMux);
        displayMode=!displayMode; motorRunning=false;
        portEXIT_CRITICAL(&cmdMux);
        setMotorCmd(2);
        server.send(200,"text/plain","ok");
    });
    server.on("/movement/toggle", [](){
        if(!checkToken()) return;
        if(drivingLocked()) return;
        bool mr; portENTER_CRITICAL(&cmdMux); mr=motorRunning; motorRunning=!mr; portEXIT_CRITICAL(&cmdMux);
        if(mr) setMotorCmd(2);
        server.send(200,"text/plain","ok");
    });
    server.on("/movement/on", [](){
        if(!checkToken()) return;
        if(drivingLocked()) return;
        portENTER_CRITICAL(&cmdMux); motorRunning=true; portEXIT_CRITICAL(&cmdMux);
        server.send(200,"text/plain","ok");
    });
    server.on("/movement/off", [](){
        if(!checkToken()) return;
        portENTER_CRITICAL(&cmdMux); motorRunning=false; portEXIT_CRITICAL(&cmdMux);
        setMotorCmd(2); server.send(200,"text/plain","ok");
    });
    server.on("/sound/toggle", [](){
        if(!checkToken()) return;
        bool se; portENTER_CRITICAL(&cmdMux); se=soundEnabled; portEXIT_CRITICAL(&cmdMux);
        if(se) stopSound();
        portENTER_CRITICAL(&cmdMux); soundEnabled=!se; portEXIT_CRITICAL(&cmdMux);
        server.send(200,"text/plain","ok");
    });
    server.on("/sound/play", [](){
        if(!checkToken()) return;

        if (!server.hasArg("track")) {
            server.send(400,"text/plain","Track ontbreekt");
            return;
        }

        int track = server.arg("track").toInt();
        if (track < 1 || track > 255) {
            server.send(400,"text/plain","Track moet 1-255 zijn");
            return;
        }

        bool se, available;
        portENTER_CRITICAL(&cmdMux);
        se = soundEnabled;
        available = dfplayerAvailable;
        portEXIT_CRITICAL(&cmdMux);

        if (!available) {
            server.send(503,"text/plain","DFPlayer niet beschikbaar");
            return;
        }
        if (!se) {
            server.send(409,"text/plain","Geluid staat UIT");
            return;
        }

        playSound(track);
        speak(colorForTrack(track), "Handmatig geluid");
        server.send(200,"text/plain","ok");
    });

    server.on("/sound/stop", [](){
        if(!checkToken()) return;
        stopSound();
        server.send(200,"text/plain","ok");
    });
    server.on("/volume/up", [](){if(!checkToken())return;changeVolume(1);server.send(200,"text/plain","ok");});
    server.on("/volume/down", [](){if(!checkToken())return;changeVolume(-1);server.send(200,"text/plain","ok");});
    server.onNotFound([](){server.send(404,"text/plain","Niet gevonden");});
}

void setupOTA() {
    ArduinoOTA.setHostname("nsd-dalek");
    ArduinoOTA.setPasswordHash(OTA_PASSWORD_HASH);
    ArduinoOTA.onStart([](){
        // Never drive while flashing.
        portENTER_CRITICAL(&cmdMux); motorRunning=false; portEXIT_CRITICAL(&cmdMux);
        setMotorCmd(2);
        DBGLN("OTA: Start");
    });
    ArduinoOTA.onEnd([](){DBGLN("OTA: Einde");});
    ArduinoOTA.onProgress([](unsigned int progress,unsigned int total){
        DBG("OTA: "); DBG(progress/(total/100)); DBGLN("%");
    });
    ArduinoOTA.onError([](ota_error_t error){DBG("OTA fout: ");DBGLN(error);});
    ArduinoOTA.begin();
    DBGLN("OTA klaar      : OK");
}

// =============================================================
//  SETUP  (Core 1)
// =============================================================
void setup() {
    Serial.begin(115200);
    delay(3000);   // let the supply and DFPlayer start first
    DBGLN("\n\n========================================");
    DBG("Dalek firmware : "); DBGLN(FIRMWARE_VERSION);
    DBG("Reset-reden   : "); DBGLN(esp_reset_reason());

    neopixelWrite(PIN_LED_DATA, 0, 0, 0);   // eye off
    pinMode(PIN_DOME_LIGHTS, OUTPUT);
    digitalWrite(PIN_DOME_LIGHTS, LOW);

    prefs.begin("dalek");
    volume = constrain(prefs.getInt("volume", DEFAULT_VOLUME), 0, 30);

    Serial2.begin(9600, SERIAL_8N1, PIN_DFPLAYER_RX, PIN_DFPLAYER_TX);
    bool dfOK=false;
    int retries=10;
    while(!dfOK && retries-- > 0){
        if(mp3.begin(Serial2)) dfOK=true;
        else {DBGLN("DFPlayer not ready, retrying...");delay(250);}
    }
    portENTER_CRITICAL(&cmdMux); dfplayerAvailable=dfOK; if(!dfOK) soundEnabled=false; portEXIT_CRITICAL(&cmdMux);
    if(dfOK){mp3.volume(volume);DBGLN("DFPlayer      : OK");}
    else DBGLN("DFPlayer      : NIET GEVONDEN — geluid uitgeschakeld");

    // Ultrasonic pin mapping: GPIO32 trigger, GPIO34 right PWM,
    // GPIO35 center PWM, GPIO33 left PWM.
    pinMode(PIN_SONIC_TRIGGER,OUTPUT);
    pinMode(PIN_SONIC_RIGHT,INPUT);
    pinMode(PIN_SONIC_CENTER,INPUT);
    pinMode(PIN_SONIC_LEFT,INPUT);

    attachInterrupt(digitalPinToInterrupt(PIN_SONIC_RIGHT), sensorRightISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_SONIC_CENTER), sensorCenterISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_SONIC_LEFT),  sensorLeftISR,  CHANGE);
    DBGLN("Ultrasonic sequential-chain interrupts attached");

    domeStateStart=millis(); domeState=DOME_BOOT;
    DBGLN("Boot animation started");
    while(updateDomeFSM()) { yield(); }
    DBGLN("Boot complete");
    playRandom(sndSigh);
    speak(EYE_BORED, "Opstarten");

    DBGLN("----------------------------------------");
    DBG("WiFi SSID     : "); DBGLN(WIFI_SSID);
    DBGLN("Verbinden...");
    WiFi.begin(WIFI_SSID,WIFI_PASSWORD);
    int wifiRetries=40;
    while(WiFi.status()!=WL_CONNECTED && wifiRetries-- > 0){delay(500);DBG(".");}
    DBGLN("");
    if(WiFi.status()==WL_CONNECTED){
        DBGLN("WiFi-status   : VERBONDEN");
        DBG("IP-adres      : "); DBGLN(WiFi.localIP());
        DBG("Gateway       : "); DBGLN(WiFi.gatewayIP());
        DBG("Signaal (RSSI): "); DBG(WiFi.RSSI()); DBGLN(" dBm");
        DBG("Kanaal        : "); DBGLN(WiFi.channel());
        DBG("MAC-adres     : "); DBGLN(WiFi.macAddress());
        setupOTA();
        otaStarted = true;
        lastWifiStatus = WL_CONNECTED;
    }else{
        DBGLN("WiFi-status   : FOUT — offline modus");
        lastWifiStatus = WiFi.status();
    }
    DBGLN("----------------------------------------");

    setupWebRoutes();
    server.begin();
    DBGLN("Web server started");

    xTaskCreatePinnedToCore(motorTask,"motorTask",8192,NULL,1,NULL,0);
    DBGLN("Motor task started on Core 0");
}

// =============================================================
//  LOOP  (Core 1)  -  web server + dome FSM
// =============================================================
void loop() {
    server.handleClient();
    processDFPlayerEvents();
    if (otaStarted) ArduinoOTA.handle();
    esp_task_wdt_reset();

    static int prevDomeCmd=-1;
    static unsigned long lastHB=millis();

    // WiFi state machine: reconnect attempts never block the main loop.
    wl_status_t wifiStatus = WiFi.status();
    if (wifiStatus != lastWifiStatus) {
        lastWifiStatus = wifiStatus;
        DBG("[WiFi] status = "); DBGLN((int)wifiStatus);
        if (wifiStatus == WL_CONNECTED) {
            DBGLN("[WiFi] VERBONDEN");
            DBG("[WiFi] SSID    : "); DBGLN(WiFi.SSID());
            DBG("[WiFi] IP      : "); DBGLN(WiFi.localIP());
            DBG("[WiFi] Gateway : "); DBGLN(WiFi.gatewayIP());
            DBG("[WiFi] RSSI    : "); DBG(WiFi.RSSI()); DBGLN(" dBm");
            DBG("[WiFi] Channel : "); DBGLN(WiFi.channel());
            DBG("[WiFi] MAC     : "); DBGLN(WiFi.macAddress());
            if (!otaStarted) {
                setupOTA();
                otaStarted = true;
            }
        }
    }

    if (wifiStatus != WL_CONNECTED && millis() - lastWifiAttempt >= 10000UL) {
        lastWifiAttempt = millis();
        DBGLN("[WiFi] reconnect poging...");
        WiFi.reconnect();
    }

    if(millis()-lastHB>=30000UL){
        lastHB=millis();
        DBG("[HB] uptime=");DBG(millis()/1000);DBG("s heap=");DBG(ESP.getFreeHeap());
        DBGLN(wifiStatus==WL_CONNECTED?" wifi=OK":" wifi=DOWN");
    }

    processDomeCmd(prevDomeCmd);

    // While driving he is not bored.
    bool driving; portENTER_CRITICAL(&cmdMux); driving=motorRunning && !displayMode; portEXIT_CRITICAL(&cmdMux);
    if(driving){
        if(asleep) domeState=DOME_IDLE;
        resetBoredom();
    }

    updateBoredom();
    delay(1);
}