#pragma once

// =============================================================
//  config.h - Dalek ESP32 unified firmware - V0.67
//
//  Edit pin assignments, thresholds and motor flags here.
//
//  WiFi credentials AND API token live in secrets.ini
//  (never commit that file).
// =============================================================

// =============================================================
//  DEBUG
// =============================================================

#define DEBUG

#ifdef DEBUG
  #define DBG(x)   Serial.print(x)
  #define DBGLN(x) Serial.println(x)
#else
  #define DBG(x)
  #define DBGLN(x)
#endif

// =============================================================
//  SECURITY
// =============================================================

#ifndef API_TOKEN
  #define API_TOKEN "change_me_dalek_token"
#endif

#ifndef WEB_USER
  #define WEB_USER "dalek"
#endif

#ifndef WEB_PASSWORD
  #error "WEB_PASSWORD ontbreekt: voeg het toe aan secrets.ini"
#endif

#ifndef OTA_PASSWORD_HASH
  #error "OTA_PASSWORD_HASH ontbreekt: voeg het toe aan secrets.ini"
#endif

// =============================================================
//  PIN ASSIGNMENTS
//  ESP32 DevKitC V4 - ESP32-WROOM-32U, 38 pin
// =============================================================

// -- Ultrasonic sensors (Maxbotix EZ1, PWM output) ------------
//    GPIO32 = external trigger -> RX of FIRST sensor (right)
//    TX right -> RX center -> TX center -> RX left
//    GPIO34 = right sensor PW output
//    GPIO35 = center sensor PW output
//    GPIO33 = left sensor PW output
//
//    Sensors are powered from 5V. Their PW outputs can therefore
//    reach 5V and MUST NOT be connected directly to the ESP32.
//    Use one voltage divider per PW signal, e.g. 10k from PW to
//    the GPIO and 20k from GPIO to GND (~3.33V at the ESP32 pin).
//
//    Optional 10k pulldown resistors are not needed when the
//    voltage-divider resistors are installed as shown above.

#define PIN_SONIC_TRIGGER   32   // external trigger -> RX of FIRST sensor (right)
#define PIN_SONIC_RIGHT     34   // PWM output of right sensor
#define PIN_SONIC_CENTER    35   // PWM output of center sensor
#define PIN_SONIC_LEFT      33   // PWM output of left sensor

// -- Stepper motors (Big Easy Driver: STEP + DIR) -------------
#define PIN_LEFT_STEP       25
#define PIN_LEFT_DIR        26
#define PIN_RIGHT_STEP      27
#define PIN_RIGHT_DIR       14

// -- Motor direction inversion --------------------------------
#define INVERT_LEFT_MOTOR   false
#define INVERT_RIGHT_MOTOR  false

// -- DFPlayer Mini (hardware UART2) ----------------------------
#define PIN_DFPLAYER_RX     17
#define PIN_DFPLAYER_TX     16

// -- FastLED WS2811 eyestalk ----------------------------------
#define PIN_LED_DATA         4
#define NUM_LEDS             1
#define PIN_DOME_LIGHTS      23   // via 1k to the TIP120 base
#define LED_CHIPSET         WS2811
#define LED_COLOR_ORDER     RGB

// =============================================================
//  SENSOR THRESHOLDS (centimetres)
// =============================================================

#define SONIC_MIN_CM         30
#define SONIC_MID_CM         50
#define SONIC_MAX_CM        300
#define SONIC_HYSTERESIS_CM   8

// Escape manoeuvre (centre blocked or boxed in)
#define ESCAPE_BACK_MS             1500UL  // reverse time
#define ESCAPE_TURN_MS             2000UL  // pivot time
#define ESCAPE_MAX_TRIES              3    // then stop and wait

#define SONIC_MAX_MISSES              4   // missed readings before fault
#define SONIC_PULSE_TIMEOUT_US       20000UL

// =============================================================
//  MOTOR SETTINGS
// =============================================================

#define MOTOR_MAX_SPEED              2000
#define MOTOR_ACCEL                  2000
#define MOTOR_TURN_SPEED   (MOTOR_MAX_SPEED / 2)  // pivot speed

// =============================================================
//  SOUND / LED SETTINGS
// =============================================================

#define DEFAULT_VOLUME               25
// Boredom stages: time since the last visitor
#define BORED_SIGH_MS             120000UL  //  2 min
#define BORED_MUMBLE_MS           300000UL  //  5 min
#define BORED_SELFTEST_MS         600000UL  // 10 min
#define BORED_PRACTICE_MS         900000UL  // 15 min
#define BORED_SLEEP_MS           1200000UL  // 20 min
#define SNORE_INTERVAL_MS         120000UL  // while asleep
#define BOOT_DELAY_MS                6000UL  // boot flashing, total
#define BOOT_FLASH_MS                1000UL  // time per colour
#define EYE_REST_LEVEL                 160   // resting green, 0-255
#define EYE_RETURN_MS               5000UL  // fade back after speaking

// =============================================================
//  DFPLAYER FILES
// =============================================================


#define SND_FOLDER                   10
#define SND_EXTERMINATE              1
#define SND_MOAN                     3
#define SND_STAY_AWAY                4
#define SND_REALLY_BORED            10
