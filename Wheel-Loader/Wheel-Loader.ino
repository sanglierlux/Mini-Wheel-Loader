/*
  RC Wheel Loader V17
  Based on the ProfBoots Mini-Loader sketch (github.com/ProfBoots/Mini-Wheel-Loader).
  For the PCB ordered after March 6, 2026 (bucket/arm driver on pin 19).

  CONTROLLER BUTTONS (PS4, the PS5 controller is the same)
    L = left, R = right. 1 = upper button, 2 = lower trigger, 3 = the stick pressed in.

    Front, left side
      Left stick up/down        Drive forward/backward (smooth start and stop)
      L3                        Press the LEFT STICK straight down until it clicks.
                                Steering mode: follow the stick / hold position
      D-pad (4 arrows)          Left/right: steering trim, 1 degree per press (saved)
                                Quick coupler, 3 quick presses: down = unlock, up = lock.
                                Lock it again soon, the servo stays on while it is unlocked
    Front, right side
      Right stick left/right    Steer
      R3                        Press the RIGHT STICK straight down until it clicks.
                                Lights: on, turn signals, hazards, off. Each time they go
                                off, the aux light changes too.
      Cross    (bottom button)  Attachment motor while held, direction 1
      Triangle (top button)     Attachment motor while held, direction 2
      Circle   (right button)   3 quick presses: attachment stays on, direction 1
      Square   (left button)    3 quick presses: attachment stays on, direction 2
                                Circle or Square once: stop it
    Back edge, index fingers
      L1 (left, upper button)   Arm one way, soft start
      L2 (left, lower trigger)  Arm the other way, the further you pull, the faster
      R1 (right, upper button)  Bucket one way, soft start
      R2 (right, lower trigger) Bucket the other way, the further you pull, the faster
    Middle
      Options (right of the touchpad)  Slow mode on (1 rumble) / off (2 rumbles)
      PS (between the sticks)          Controller on; hold 10 s: controller off.
                                       In WiFi mode: go back to driving
      3 rumbles by itself              Battery of the controller low, charge it
      Share + Options, hold 3 s        Stop driving and switch WiFi on, for an upload
      Share (left of the touchpad)     Pairing: hold Share + PS until the light flashes quickly

  STEERING MODES (L3)
    Follow the stick   The wheels go back to the centre when you let go of the right stick.
                       When the loader stands still they first go a little past the centre,
                       because the tyres hold them back (STEERING_PAST_CENTER_...).
    Hold position      The wheels stay where you left them. The further you push the stick,
                       the faster they turn.
    In both modes the wheels turn smoothly (STEERING_SPEED, STEERING_SMOOTH_MS) and never go
    against the mechanical end stops (STEERING_STOP_LEFT, STEERING_STOP_RIGHT). Pushing against
    a stop would make the servo draw a lot of current from the 5 V supply.
    The turn signals (R3) blink in both modes while the wheels are turned more than
    TURN_SIGNAL_DEGREES.

  SAFETY: THE MOTORS STOP BY THEMSELVES
    - when the controller is off or silent for SIGNAL_TIMEOUT_MS
    - when fewer than MIN_MESSAGES_PER_SECOND arrive, because old commands could come late.
      Let go of the sticks and buttons once before it drives again.
    - when the program freezes. The ESP32 then also restarts after a few seconds.

  REVERSE BEEPER
    An active 3-24 V beeper (it sounds by itself when it gets power) on the RPR terminal. It
    beeps while the loader drives backward and is silent when the motors stop, also in a safety
    stop and in WiFi mode. BEEPER_VOLUME sets the volume. Plus goes to the GPIO 32 side, the one
    next to BLD-T. No sound: swap the two wires or change BEEPER_REVERSED.

  BOOT BUTTON ON THE ESP32
    While driving:   short press   Stop driving and switch WiFi on
                     hold 5 s      Forget all paired controllers
    In WiFi mode:    short press   Switch WiFi off and go back to driving
                     hold 5 s      Open the WiFi setup page, for example for another network

  NAME
    The loader has one name for the network port, the WiFi setup network and Bluetooth:
    "wheel-loader-" and the last 4 digits of the ESP32's own serial number (MAC address), for
    example wheel-loader-1a2b. So two boards never look the same. The log shows it at start.

  WIFI MODE
    WiFi and the controller share one radio, and WiFi makes the controller lag. So WiFi is
    off while you drive, and the controls are off while WiFi is on. The loader joins the
    saved network. If it can't, it opens a network without a password:
    join it with a phone and the setup page opens.
    Start it:  hold Share + Options for 3 s (the controller rumbles and switches off), or
               press BOOT.
    Leave it:  press PS on the controller, or press BOOT. If the controller switches off when
               the loader restarts, press PS once more. The loader also goes back to driving
               after an upload, or after WIFI_MODE_MINUTES.

    ESP32's own LED               Lights LT1 and LT2       Meaning
    Even blinking                 Same as the LED          Connecting to WiFi
    Two short flashes, pause      Left and right in turn   Setup page is open (access point)
    One short flash every 2 s     Same as the LED          Connected, ready for an upload
    Very fast flicker             Same as the LED          Uploading

    The LED shares GPIO 2 with a drive motor, so while driving it follows that motor.

  WIRELESS UPLOAD
    Start WiFi mode and wait for one short flash every 2 seconds. Choose the "wheel-loader-..." network port in the
    Arduino IDE and enter UPDATE_PASSWORD.

  LIVE LOG OVER BLUETOOTH
    Works while you drive. Connect to "wheel-loader-..." with a Bluetooth LE terminal that knows
    the Nordic UART service: Bluefruit Connect (iPhone, Android) or NeutralNUS Terminal (PC).
    It first shows what happened before, then everything live. The same text goes to the USB
    Serial Monitor at 115200. There is no Bluetooth log in WiFi mode.
    "steer" is the steering angle with the trim, "stick" the right stick (near 0 when released).
    "gap" is the longest wait between two controller messages. Over SIGNAL_TIMEOUT_MS the
    motors stop. "msg/s" is how many messages arrive per second.
    "battery" is the battery of the controller, in steps of 10%. The loader's own battery is not
    measured.

  ARDUINO IDE SETTINGS
    Board:             esp32_bluepad32 > ESP32 Dev Module (version 4.1.0)
    Partition Scheme:  Minimal SPIFFS (1.9MB APP with OTA)
    Libraries:         ESP32Servo by Kevin Harrington, WiFiManager 2.0.17 by tzapu
*/

#include <Arduino.h>
#include <ArduinoOTA.h>
#include <Bluepad32.h>
#include <ESP32Servo.h>
#include <Preferences.h>
#include <Ticker.h>
#include <WiFi.h>
#include <WiFiManager.h>
#include <esp_bt.h>
#include <esp_task_wdt.h>

#include "BleLog.h"

#if ESP_ARDUINO_VERSION_MAJOR != 2
#error "Select the board under esp32_bluepad32 (version 4.1.0), not the plain esp32 package."
#endif

// ---------- Settings you may want to change ----------

const char *SKETCH_NAME = "Wheel Loader V17";  // shown in the log
const char *LOADER_NAME = "wheel-loader";  // the last 4 digits of the serial number are added
// Asked for when uploading over WiFi. Your own password goes in Secrets.h, which git ignores:
//   const char *UPDATE_PASSWORD = "your password";
#if __has_include("Secrets.h")
#include "Secrets.h"
#else
const char *UPDATE_PASSWORD = "change-me";
#endif
const unsigned long WIFI_MODE_MINUTES = 30;           // then back to driving
const unsigned long WIFI_BUTTONS_MS = 3000;  // how long to hold Share + Options for WiFi mode
const unsigned long WIFI_CONNECT_TIMEOUT_MS = 30000;  // then the setup page opens
const int UPLOAD_TIMEOUT_MS = 10000;                  // longest pause in an upload

const int SLOW_MODE_PERCENT = 45;
const unsigned long DRIVE_ACCEL_MS = 600;  // stop to full speed
const unsigned long DRIVE_BRAKE_MS = 250;  // full speed to stop
const unsigned long LIFT_SOFT_START_MS = 700;
const int LIFT_MIN_POWER = 90;  // lowest power (0-255) that still moves the arm and bucket

// The motors stop when nothing is received for this long. PS4/PS5 controllers send all the
// time. A controller that only sends when something changes doesn't work with these limits.
const unsigned long SIGNAL_TIMEOUT_MS = 250;

// A PS4 controller sends about 150 messages per second. With far fewer, commands arrive late.
const int MIN_MESSAGES_PER_SECOND = 50;
const unsigned long LINK_CHECK_MS = 500;

// The controller rumbles 3 times when its battery is this low, and again after some minutes
const int LOW_BATTERY_PERCENT = 10;
const unsigned long BATTERY_WARNING_MINUTES = 5;

const unsigned long FREEZE_STOP_MS = 500;  // motors off when the program hangs for this long
const int FREEZE_RESTART_SECONDS = 5;

const int TURN_SIGNAL_DEGREES = 10;      // steering angle where the turn signals start
const int TURN_SIGNAL_OFF_DEGREES = 6;   // and where they stop again

// A released stick rarely rests at exactly 0. Below this (of 512) the steering counts it as
// released, so the wheels get exactly the centre.
const int STEERING_DEADZONE = 40;

// Where the steering hits its mechanical end stops, as "steer" in the log shows it (trim
// included). The wheels stop STEERING_STOP_MARGIN degrees earlier, whatever the trim is.
const int STEERING_STOP_LEFT = -30;
const int STEERING_STOP_RIGHT = 23;
const int STEERING_STOP_MARGIN = 2;
const float STEERING_SPEED = 60;       // highest speed in degrees per second. Lower = softer
const float STEERING_SMOOTH_MS = 120;  // how gently it slows down at the end. Higher = softer
const float STEERING_MIN_SPEED = 25;   // not slower than this, so it doesn't creep and stick

// When the loader stands still, the tyres hold the steering back just before the centre. So the
// servo first goes this many degrees past the centre, waits a moment and then goes to 0.
// Still not back at the centre: raise it. Ends up on the other side: lower it. 0 = off.
const float STEERING_PAST_CENTER_FROM_RIGHT = 4;
const float STEERING_PAST_CENTER_FROM_LEFT = 3;
const float STEERING_PAST_CENTER_MIN_TURN = 5;  // not after smaller turns than this
const unsigned long STEERING_PAST_CENTER_MS = 150;

// Quick coupler servo, in degrees
const int COUPLER_LOCKED = 40;
const int COUPLER_UNLOCKED = 85;
const unsigned long COUPLER_LOCK_MS = 2000;  // time to lock, then the servo is switched off
const unsigned long COUPLER_STOP_MS = 40;    // two servo periods, so the last pulse is complete

// Reverse beeper on the RPR terminal, an active 3-24 V beeper
const unsigned long BEEPER_ON_MS = 500;   // length of a beep
const unsigned long BEEPER_OFF_MS = 500;  // and of the silence after it
const int BEEPER_VOLUME = 75;             // percent, 100 = steady power, 0 = no beeper
const bool BEEPER_REVERSED = false;       // false = the GPIO 32 side is +

// ---------- Pins ----------

#define LT1 15
#define LT2 27
#define LT3 14
#define steeringServoPin 23
#define attachmentServoPin 22
#define beeperPin0 32  // RPR terminal
#define beeperPin1 33
#define bootButtonPin 0

// Each motor uses two PWM channels. ESP32Servo takes channels 0 and 1, so those are
// left alone. The beeper has channel 8, and 9 stays free because it shares the beeper's timer.
struct Motor {
  uint8_t pin0, pin1;
  uint8_t channel0, channel1;
};

const Motor driveA = { 4, 2, 2, 3 };
const Motor driveB = { 12, 13, 4, 5 };
const Motor arm = { 17, 16, 6, 7 };
const Motor bucket = { 18, 19, 10, 11 };
const Motor attachment = { 26, 25, 12, 13 };
const Motor *const motors[] = { &driveA, &driveB, &arm, &bucket, &attachment };

const int PWM_FREQUENCY = 1000;
const int PWM_BITS = 8;

const uint8_t beeperPin = BEEPER_REVERSED ? beeperPin1 : beeperPin0;  // the other pin stays low
const int BEEPER_CHANNEL = 8;
const int BEEPER_FREQUENCY = 20000;  // too high to hear

// ESP32Servo moves a servo in steps of almost 2 degrees. The steering has its own PWM channel
// with 16 bits instead, for steps too small to see. Same pulse lengths as ESP32Servo.
const int STEERING_CHANNEL = 14;
const int SERVO_FREQUENCY = 50;
const int SERVO_BITS = 16;
const float SERVO_PULSE_0 = 544;     // microseconds at 0 degrees
const float SERVO_PULSE_180 = 2400;  // and at 180 degrees

// ---------- State ----------

Servo attachmentServo;
Preferences settings;
WiFiManager wifiManager;
Ticker wifiLights;
Ticker freezeCheck;

ControllerPtr controller = nullptr;
unsigned long lastInputTime = 0;
bool signalLost = true;

bool linkWeak = true;        // until enough messages have arrived
bool waitForNeutral = true;  // after a weak connection, let go of everything once
int linkMessages = 0;
unsigned long linkCheckStart = 0;

volatile unsigned long lastLoopTime = 0;
volatile bool wasFrozen = false;
bool freezeProtection = false;

enum WifiState { WIFI_CONNECTING, WIFI_SETUP_PAGE, WIFI_READY, WIFI_UPLOADING };
String loaderName;

bool wifiMode = false;  // chosen at start, the controls are off while it is true
volatile WifiState wifiState = WIFI_CONNECTING;
unsigned long wifiModeStart = 0;
unsigned long wifiConnectStart = 0;
bool wifiWasConnected = false;

float driveSpeed = 0;  // -255..255, what the motors get now
int driveTarget = 0;   // -255..255, what the stick asks for
unsigned long lastDriveUpdate = 0;
bool slowMode = false;

// Degrees from centre, without trim
float steeringTarget = 0;    // what the stick asks for
float steeringPosition = 0;  // what the servo gets now
int steeringOffset = 0;      // the same in whole degrees
int steeringStick = 0;       // the right stick, -512..511, for the log
int steeringTrim = 0;
int savedTrim = 0;
unsigned long trimChangedTime = 0;
bool holdSteering = false;
unsigned long lastSteeringStep = 0;
unsigned long lastSteeringUpdate = 0;
int steeringTurnedTo = 0;  // 1 right, -1 left, 0 when back at the centre
unsigned long pastCenterSince = 0;

struct Lift {
  int direction;  // 1, -1 or 0
  unsigned long startTime;
};
Lift armLift = { 0, 0 };
Lift bucketLift = { 0, 0 };

bool attachmentLatched = false;

enum CouplerState { COUPLER_OFF, COUPLER_OPEN, COUPLER_LOCKING, COUPLER_STOPPING };
CouplerState couplerState = COUPLER_OFF;
unsigned long couplerTime = 0;

int lightMode = 0;  // 0 off, 1 on, 2 turn signals, 3 hazards
bool auxLight = false;
bool signalLeft = false;
bool signalRight = false;

// Counts quick presses of one button
struct TapCounter {
  int count;
  unsigned long firstPress;
};
TapCounter circleTaps = { 0, 0 };
TapCounter squareTaps = { 0, 0 };
TapCounter couplerUpTaps = { 0, 0 };
TapCounter couplerDownTaps = { 0, 0 };

unsigned long wifiButtonsSince = 0;  // since when Share + Options are held, 0 if they aren't
bool optionsUsedForWifi = false;     // then Options doesn't change slow mode

// Buttons as they were in the previous report, to detect new presses
struct Buttons {
  bool circle, square, l3, r3, options, attachment;
  uint8_t dpad;
};
Buttons previous = {};

enum BootPress { BOOT_NONE, BOOT_SHORT, BOOT_LONG };
unsigned long bootPressStart = 0;
bool bootReleased = false;  // a press only counts once the button has been up
unsigned long lastStatusTime = 0;
unsigned long longestGap = 0;  // between controller messages, since the last status line
unsigned long messageCount = 0;
int controllerBattery = 0;  // percent, from the last message
bool batteryWarned = false;
unsigned long batteryWarningTime = 0;
int rumblesLeft = 0;
unsigned long lastRumbleTime = 0;

// ---------- Log ----------

// To USB and Bluetooth. Never waits.
void logEvent(const char *format, ...) {
  char line[BLE_LOG_LINE];
  int start = snprintf(line, sizeof(line), "[%.1f] ", millis() / 1000.0);
  va_list arguments;
  va_start(arguments, format);
  vsnprintf(line + start, sizeof(line) - start, format, arguments);
  va_end(arguments);
  Serial.println(line);
  sendToBleLog(line);
}

const char *resetReason() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "power on";
    case ESP_RST_SW: return "restart by the sketch";
    case ESP_RST_BROWNOUT: return "BROWNOUT, the supply voltage dropped";
    case ESP_RST_PANIC: return "CRASH";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT: return "WATCHDOG, the program hung";
    default: return "other";
  }
}

String makeName() {
  uint64_t mac = ESP.getEfuseMac();  // the first byte of the address is the lowest one
  char ending[6];
  snprintf(ending, sizeof(ending), "-%02x%02x", (uint8_t)(mac >> 32), (uint8_t)(mac >> 40));
  return String(LOADER_NAME) + ending;
}

// ---------- Motors ----------

void setMotor(const Motor &motor, int power) {
  power = constrain(power, -255, 255);
  ledcWrite(motor.channel0, power > 0 ? power : 0);
  ledcWrite(motor.channel1, power < 0 ? -power : 0);
}

void setupMotorPins() {
  for (const Motor *motor : motors) {
    pinMode(motor->pin0, OUTPUT);
    pinMode(motor->pin1, OUTPUT);
    digitalWrite(motor->pin0, LOW);
    digitalWrite(motor->pin1, LOW);
  }
  pinMode(beeperPin0, OUTPUT);
  pinMode(beeperPin1, OUTPUT);
  digitalWrite(beeperPin0, LOW);
  digitalWrite(beeperPin1, LOW);
}

void setupMotorPwm() {
  for (const Motor *motor : motors) {
    ledcSetup(motor->channel0, PWM_FREQUENCY, PWM_BITS);
    ledcSetup(motor->channel1, PWM_FREQUENCY, PWM_BITS);
    ledcAttachPin(motor->pin0, motor->channel0);
    ledcAttachPin(motor->pin1, motor->channel1);
  }
  ledcSetup(BEEPER_CHANNEL, BEEPER_FREQUENCY, PWM_BITS);
  ledcAttachPin(beeperPin, BEEPER_CHANNEL);
  ledcWrite(BEEPER_CHANNEL, 0);
}

// ---------- Reverse beeper ----------

bool backingUp = false;
unsigned long backingUpSince = 0;

void setBeeper(bool on) {
  ledcWrite(BEEPER_CHANNEL, on ? constrain(BEEPER_VOLUME, 0, 100) * 255 / 100 : 0);
}

// Never waits. A positive drive speed is backward.
void updateBeeper() {
  bool backward = driveSpeed > 0;
  if (backward && !backingUp) backingUpSince = millis();
  backingUp = backward;
  setBeeper(backingUp && (millis() - backingUpSince) % (BEEPER_ON_MS + BEEPER_OFF_MS) < BEEPER_ON_MS);
}

void stopAllMotors() {
  driveTarget = 0;
  driveSpeed = 0;
  armLift.direction = 0;
  bucketLift.direction = 0;
  attachmentLatched = false;
  previous.attachment = false;
  wifiButtonsSince = 0;
  for (const Motor *motor : motors) setMotor(*motor, 0);
  setBeeper(false);
}

// ---------- Small helpers ----------

// Returns true on the third press within windowMs
bool tripleTap(TapCounter &taps, unsigned long windowMs) {
  unsigned long now = millis();
  if (taps.count == 0 || now - taps.firstPress > windowMs) {
    taps.count = 0;
    taps.firstPress = now;
  }
  taps.count++;
  if (taps.count < 3) return false;
  taps.count = 0;
  return true;
}

void rumbleNow() {
  if (controller) controller->playDualRumble(0, 150, 0x80, 0x80);
}

// One after the other. The controller library would join them into one long rumble.
void rumble(int times) {
  rumblesLeft = times;
}

void updateRumble() {
  if (!controller) rumblesLeft = 0;
  if (rumblesLeft == 0 || millis() - lastRumbleTime < 350) return;
  lastRumbleTime = millis();
  rumblesLeft--;
  rumbleNow();
}

void moveCoupler(int position) {
  if (!attachmentServo.attached()) attachmentServo.attach(attachmentServoPin);
  attachmentServo.write(position);
  couplerState = position == COUPLER_LOCKED ? COUPLER_LOCKING : COUPLER_OPEN;
  couplerTime = millis();
  logEvent("Quick coupler %s", position == COUPLER_LOCKED ? "lock" : "unlock");
}

// How far the wheels can turn from the trimmed centre without touching an end stop
float steeringLimitLeft() {
  return STEERING_STOP_LEFT + STEERING_STOP_MARGIN - steeringTrim;
}

float steeringLimitRight() {
  return STEERING_STOP_RIGHT - STEERING_STOP_MARGIN - steeringTrim;
}

void writeSteering() {
  steeringPosition = constrain(steeringPosition, steeringLimitLeft(), steeringLimitRight());
  steeringOffset = lroundf(steeringPosition);
  float angle = 90 + steeringPosition + steeringTrim;
  float pulse = SERVO_PULSE_0 + angle * (SERVO_PULSE_180 - SERVO_PULSE_0) / 180;
  ledcWrite(STEERING_CHANNEL, lroundf(pulse * SERVO_FREQUENCY * (1 << SERVO_BITS) / 1000000));
}

void setupSteering() {
  ledcSetup(STEERING_CHANNEL, SERVO_FREQUENCY, SERVO_BITS);
  writeSteering();  // before the pin is connected, so the first pulse is already right
  ledcAttachPin(steeringServoPin, STEERING_CHANNEL);
  lastSteeringUpdate = millis();
}

void restartInWifiMode() {
  stopAllMotors();
  rumbleNow();
  logEvent("WiFi mode, controls off. This log stops here");
  attachmentServo.release();
  settings.putBool("wifi", true);
  delay(300);  // lets the Bluetooth log go out
  if (controller) controller->disconnect();
  delay(200);
  ESP.restart();
}

// ---------- Controller ----------

void onConnectedController(ControllerPtr ctl) {
  if (controller != nullptr) {
    logEvent("A controller is already connected, ignoring the second one");
    ctl->disconnect();
    return;
  }
  logEvent("Controller connected: %s", ctl->getModelName().c_str());
  controller = ctl;
  BP32.enableNewBluetoothConnections(false);  // searching takes radio time
  previous = {};
  batteryWarned = false;
  lastInputTime = millis();
}

void onDisconnectedController(ControllerPtr ctl) {
  if (controller != ctl) return;
  logEvent("Controller disconnected, last message %lu ms ago, battery %d%%", millis() - lastInputTime, controllerBattery);
  controller = nullptr;
  stopAllMotors();
  BP32.enableNewBluetoothConnections(true);
}

void processThrottle(int axisY) {
  int power = constrain(axisY / 2, -255, 255);
  if (abs(power) <= 15) power = 0;
  if ((power == 0) != (driveTarget == 0)) logEvent("Drive stick %s", power == 0 ? "back to neutral" : power < 0 ? "forward" : "backward");
  if (slowMode) power = power * SLOW_MODE_PERCENT / 100;
  driveTarget = power;
}

// Only sets the target, updateSteering() moves the servo
void processSteering(int axisRX) {
  unsigned long now = millis();
  steeringStick = axisRX;
  if (!holdSteering) {
    // From the edge of the deadzone to full stick is the whole range on each side
    float stick = max(abs(axisRX) - STEERING_DEADZONE, 0) / (512.0f - STEERING_DEADZONE);
    steeringTarget = roundf(stick * (axisRX < 0 ? steeringLimitLeft() : steeringLimitRight()));
  } else if (abs(axisRX) > STEERING_DEADZONE) {
    unsigned long elapsed = min(now - lastSteeringStep, 50UL);
    steeringTarget += axisRX / 512.0f * STEERING_SPEED * elapsed / 1000;
  }
  steeringTarget = constrain(steeringTarget, steeringLimitLeft(), steeringLimitRight());
  lastSteeringStep = now;
}

// bumper: soft start to full speed. trigger: speed follows how far it is pulled.
void processLift(const Motor &motor, Lift &lift, bool bumper, bool triggerPressed, int trigger) {
  int direction = bumper ? 1 : (triggerPressed || trigger > 40) ? -1 : 0;
  if (direction != lift.direction) {
    lift.direction = direction;
    lift.startTime = millis();
  }
  if (direction == 0) {
    setMotor(motor, 0);
    return;
  }
  int power;
  if (direction < 0 && trigger > 0) {
    power = map(constrain(trigger, 40, 1000), 40, 1000, LIFT_MIN_POWER, 255);
  } else {
    // Bumper, or a controller whose triggers are plain buttons
    unsigned long held = min(millis() - lift.startTime, LIFT_SOFT_START_MS);
    power = map(held, 0, LIFT_SOFT_START_MS, LIFT_MIN_POWER, 255);
  }
  setMotor(motor, direction * power);
}

void processAttachment(bool cross, bool triangle, bool circlePressed, bool squarePressed) {
  if (attachmentLatched) {
    if (circlePressed || squarePressed) {
      attachmentLatched = false;
      circleTaps.count = 0;
      squareTaps.count = 0;
      setMotor(attachment, 0);
      logEvent("Attachment off");
    }
    return;
  }
  if (circlePressed && tripleTap(circleTaps, 600)) {
    attachmentLatched = true;
    setMotor(attachment, 255);
    logEvent("Attachment stays on, direction 1");
  } else if (squarePressed && tripleTap(squareTaps, 600)) {
    attachmentLatched = true;
    setMotor(attachment, -255);
    logEvent("Attachment stays on, direction 2");
  } else {
    setMotor(attachment, cross ? 255 : triangle ? -255 : 0);
  }
}

void processDpad(uint8_t pressed) {
  if ((pressed & DPAD_UP) && tripleTap(couplerUpTaps, 800)) moveCoupler(COUPLER_LOCKED);
  if ((pressed & DPAD_DOWN) && tripleTap(couplerDownTaps, 800)) moveCoupler(COUPLER_UNLOCKED);

  int change = (pressed & DPAD_RIGHT) ? 1 : (pressed & DPAD_LEFT) ? -1 : 0;
  if (change != 0) {
    steeringTrim = constrain(steeringTrim + change, -15, 15);
    trimChangedTime = millis();
    writeSteering();
    logEvent("Steering trim %d", steeringTrim);
  }
}

void nextLightMode() {
  lightMode++;
  if (lightMode > 3) {
    lightMode = 0;
    auxLight = !auxLight;
  }
  logEvent("Light mode %d, aux light %s", lightMode, auxLight ? "on" : "off");
}

void processWifiButtons(bool share, bool options) {
  if (!share || !options) {
    wifiButtonsSince = 0;
    return;
  }
  optionsUsedForWifi = true;
  if (wifiButtonsSince == 0) wifiButtonsSince = millis();
  if (millis() - wifiButtonsSince >= WIFI_BUTTONS_MS) restartInWifiMode();
}

void processGamepad(ControllerPtr ctl) {
  processThrottle(ctl->axisY());
  processSteering(ctl->axisRX());
  processLift(arm, armLift, ctl->l1(), ctl->l2(), ctl->brake());
  processLift(bucket, bucketLift, ctl->r1(), ctl->r2(), ctl->throttle());

  Buttons now = { ctl->b(), ctl->x(), ctl->thumbL(), ctl->thumbR(), ctl->miscStart(), ctl->a() || ctl->y(), ctl->dpad() };

  processAttachment(ctl->a(), ctl->y(), now.circle && !previous.circle, now.square && !previous.square);
  processDpad(now.dpad & ~previous.dpad);

  if (now.l3 && !previous.l3) {
    holdSteering = !holdSteering;
    logEvent("Steering mode: %s", holdSteering ? "hold position" : "follow the stick");
  }
  if (now.r3 && !previous.r3) nextLightMode();
  processWifiButtons(ctl->miscSelect(), now.options);
  // When Options is released, because it can also be the start of Share + Options
  if (now.options && !previous.options && !ctl->miscSelect()) optionsUsedForWifi = false;
  if (!now.options && previous.options && !optionsUsedForWifi) {
    slowMode = !slowMode;
    rumble(slowMode ? 1 : 2);
    logEvent("Slow mode %s", slowMode ? "on" : "off");
  }

  previous = now;
}

// ---------- Things that run continuously ----------

void updateDrive() {
  unsigned long now = millis();
  unsigned long elapsed = now - lastDriveUpdate;
  if (elapsed == 0) return;
  lastDriveUpdate = now;

  // Slowing down, or changing direction, uses the quicker braking rate
  bool braking = abs(driveTarget) < fabsf(driveSpeed) || driveTarget * driveSpeed < 0;
  float step = 255.0f * elapsed / (braking ? DRIVE_BRAKE_MS : DRIVE_ACCEL_MS);
  if (driveSpeed < driveTarget) {
    driveSpeed = min(driveSpeed + step, (float)driveTarget);
  } else {
    driveSpeed = max(driveSpeed - step, (float)driveTarget);
  }
  setMotor(driveA, (int)driveSpeed);
  setMotor(driveB, (int)driveSpeed);
}

// The target, or for a moment a point past the centre when the wheels come back from a turn
float steeringGoal(unsigned long now) {
  if (steeringTarget != 0) {
    if (fabsf(steeringPosition) >= STEERING_PAST_CENTER_MIN_TURN) steeringTurnedTo = steeringPosition > 0 ? 1 : -1;
    pastCenterSince = 0;
    return steeringTarget;
  }
  // Rolling wheels find the centre by themselves
  if (holdSteering || driveSpeed != 0 || driveTarget != 0) steeringTurnedTo = 0;
  if (steeringTurnedTo == 0) return 0;

  float past = steeringTurnedTo > 0 ? -STEERING_PAST_CENTER_FROM_RIGHT : STEERING_PAST_CENTER_FROM_LEFT;
  past = constrain(past, steeringLimitLeft(), steeringLimitRight());
  if (steeringPosition != past) return past;
  if (pastCenterSince == 0) pastCenterSince = now;
  if (now - pastCenterSince < STEERING_PAST_CENTER_MS) return past;
  steeringTurnedTo = 0;
  return 0;
}

// Moves the servo to its goal: never faster than STEERING_SPEED, and slower near the end
void updateSteering() {
  unsigned long now = millis();
  unsigned long elapsed = min(now - lastSteeringUpdate, 50UL);
  if (elapsed == 0) return;
  lastSteeringUpdate = now;

  float goal = steeringGoal(now);
  float distance = goal - steeringPosition;
  if (distance == 0) return;
  float speed = min(max(fabsf(distance) * 1000 / STEERING_SMOOTH_MS, STEERING_MIN_SPEED), STEERING_SPEED);
  float step = speed * elapsed / 1000;
  if (step >= fabsf(distance)) steeringPosition = goal;
  else steeringPosition += distance > 0 ? step : -step;
  writeSteering();
}

void updateLights() {
  bool blink = (millis() / 300) % 2;
  bool left = lightMode != 0;
  bool right = lightMode != 0;
  // Starts and stops at different angles, so it doesn't flicker at the limit
  signalLeft = steeringOffset <= -(signalLeft ? TURN_SIGNAL_OFF_DEGREES : TURN_SIGNAL_DEGREES);
  signalRight = steeringOffset >= (signalRight ? TURN_SIGNAL_OFF_DEGREES : TURN_SIGNAL_DEGREES);
  if (lightMode == 2 && signalLeft) left = blink;
  if (lightMode == 2 && signalRight) right = blink;
  if (lightMode == 3) left = right = blink;
  digitalWrite(LT1, left);
  digitalWrite(LT2, right);
  digitalWrite(LT3, auxLight);
}

// Unlocked, the servo stays on, because without a signal it can move back. After locking, the
// signal ends first and the servo is disconnected later. A pulse cut in half is a wrong position.
void updateCoupler() {
  unsigned long elapsed = millis() - couplerTime;
  if (couplerState == COUPLER_LOCKING && elapsed >= COUPLER_LOCK_MS) {
    attachmentServo.release();
    couplerState = COUPLER_STOPPING;
    couplerTime = millis();
  } else if (couplerState == COUPLER_STOPPING && elapsed >= COUPLER_STOP_MS) {
    attachmentServo.detach();
    couplerState = COUPLER_OFF;
  }
}

// Saves the trim once you have stopped pressing and the loader stands still
void updateTrimStorage() {
  if (steeringTrim != savedTrim && driveSpeed == 0 && millis() - trimChangedTime > 2000) {
    settings.putInt("trim", steeringTrim);
    savedTrim = steeringTrim;
  }
}

BootPress readBootButton() {
  bool pressed = digitalRead(bootButtonPin) == LOW;
  if (!pressed) {
    bool shortPress = bootPressStart != 0 && millis() - bootPressStart >= 50;
    bootReleased = true;
    bootPressStart = 0;
    return shortPress ? BOOT_SHORT : BOOT_NONE;
  }
  if (!bootReleased) return BOOT_NONE;
  if (bootPressStart == 0) bootPressStart = millis();
  if (millis() - bootPressStart < 5000) return BOOT_NONE;
  bootReleased = false;
  bootPressStart = 0;
  return BOOT_LONG;
}

void updateBootButton() {
  BootPress press = readBootButton();
  if (press == BOOT_SHORT) restartInWifiMode();
  if (press == BOOT_LONG) {
    stopAllMotors();
    logEvent("Forgetting paired controllers");
    BP32.forgetBluetoothKeys();
    delay(1000);
    // Holding BOOT during a restart could start the ESP32 in its USB upload mode
    while (digitalRead(bootButtonPin) == LOW) {
      esp_task_wdt_reset();
      delay(10);
    }
    ESP.restart();
  }
}

void updateBatteryWarning() {
  // 0 means that the controller has not told its battery yet
  if (!controller || signalLost || controller->battery() == 0 || controllerBattery > LOW_BATTERY_PERCENT) return;
  if (batteryWarned && millis() - batteryWarningTime < BATTERY_WARNING_MINUTES * 60000) return;
  batteryWarned = true;
  batteryWarningTime = millis();
  rumble(3);
  logEvent("Controller battery low (%d%%), charge it", controllerBattery);
}

bool isMoving() {
  if (driveTarget != 0 || driveSpeed != 0 || attachmentLatched) return true;
  return armLift.direction != 0 || bucketLift.direction != 0 || previous.attachment;
}

// Every 2 seconds while something moves, every 10 seconds when still, every minute without
// a controller
void updateStatusLog() {
  unsigned long interval = !controller ? 60000 : isMoving() ? 2000 : 10000;
  if (millis() - lastStatusTime < interval) return;
  unsigned long perSecond = messageCount * 1000 / (millis() - lastStatusTime);
  lastStatusTime = millis();
  messageCount = 0;
  if (!controller) {
    logEvent("No controller, memory %u", ESP.getFreeHeap());
    return;
  }
  logEvent("drive %d/%d steer %d stick %d arm %d bucket %d gap %lu ms, %lu msg/s battery %d%% memory %u",
           (int)driveSpeed, driveTarget, steeringOffset + steeringTrim, steeringStick, armLift.direction, bucketLift.direction,
           longestGap, perSecond, controllerBattery, ESP.getFreeHeap());
  longestGap = 0;
}

// ---------- WiFi mode ----------

// The ESP32's own LED is on GPIO 2, which is also one of the two inputs for drive motor A.
// Both inputs get the same level here: equal inputs only brake the motor, they can't turn it.
void setOnboardLed(bool on) {
  digitalWrite(driveA.pin0, on);
  digitalWrite(driveA.pin1, on);
}

// Called by a timer, so the lights keep blinking while the WiFi code is busy
void updateWifiLights() {
  unsigned long now = millis();
  bool led = false;
  switch (wifiState) {
    case WIFI_CONNECTING: led = (now / 250) % 2; break;
    case WIFI_SETUP_PAGE: led = now % 1500 < 150 || (now % 1500 >= 300 && now % 1500 < 450); break;
    case WIFI_READY: led = now % 2000 < 150; break;
    case WIFI_UPLOADING: led = (now / 60) % 2; break;
  }
  bool left = led;
  bool right = led;
  if (wifiState == WIFI_SETUP_PAGE) {
    left = (now / 500) % 2;
    right = !left;
  }
  digitalWrite(LT1, left);
  digitalWrite(LT2, right);
  setOnboardLed(led);
}

void connectWifi() {
  logEvent("Connecting to WiFi");
  wifiState = WIFI_CONNECTING;
  wifiConnectStart = millis();
  WiFi.begin();  // uses the network saved by the setup page
}

void openSetupPage() {
  logEvent("WiFi setup, join the network %s", loaderName.c_str());
  ArduinoOTA.end();
  WiFi.disconnect();
  wifiState = WIFI_SETUP_PAGE;
  wifiModeStart = millis();
  wifiManager.startConfigPortal(loaderName.c_str());
}

void wifiReady() {
  logEvent("WiFi connected, address %s, signal %d dBm. Ready for an upload", WiFi.localIP().toString().c_str(), WiFi.RSSI());
  wifiState = WIFI_READY;
  wifiModeStart = millis();
  wifiWasConnected = true;
  ArduinoOTA.begin();
}

void leaveWifiMode(const char *reason) {
  logEvent("%s, back to driving", reason);
  delay(100);
  ESP.restart();
}

// Only a controller that was paired before can connect here, by pressing PS
void onControllerInWifiMode(ControllerPtr ctl) {
  ctl->disconnect();
  // Just after the start it can be the controller that has not switched off yet
  if (millis() < 5000) return;
  leaveWifiMode("PS pressed");
}

void setupUploads() {
  ArduinoOTA.setHostname(loaderName.c_str());
  ArduinoOTA.setPassword(UPDATE_PASSWORD);
  ArduinoOTA.setTimeout(UPLOAD_TIMEOUT_MS);
  ArduinoOTA.onStart([]() {
    wifiState = WIFI_UPLOADING;
    logEvent("Upload started");
  });
  ArduinoOTA.onError([](ota_error_t error) {
    logEvent("Upload failed, error %u. You can try again", error);
    wifiState = WIFI_READY;
    wifiModeStart = millis();
  });
}

void setupPortal() {
  wifiManager.setHostname(loaderName.c_str());
  wifiManager.setTitle("Wheel Loader");
  wifiManager.setConnectTimeout(WIFI_CONNECT_TIMEOUT_MS / 1000);
  wifiManager.setConfigPortalBlocking(false);
  std::vector<const char *> menu = { "wifi", "info", "exit" };
  wifiManager.setMenu(menu);

  // WiFiManager has its own upload page without a password. The setup network is open, so
  // block that page; uploads only go through ArduinoOTA with UPDATE_PASSWORD.
  wifiManager.setWebServerCallback([]() {
    auto blocked = []() {
      wifiManager.server->send(403, "text/plain", "Upload with the Arduino IDE instead");
    };
    wifiManager.server->on("/update", blocked);
    wifiManager.server->on("/u", blocked);
  });
}

void startWifiMode() {
  logEvent("%s, WiFi mode, controls off", SKETCH_NAME);
  wifiLights.attach_ms(20, updateWifiLights);
  BP32.setup(&onControllerInWifiMode, [](ControllerPtr) {});
  BP32.enableVirtualDevice(false);
  BP32.enableNewBluetoothConnections(false);
  WiFi.setHostname(loaderName.c_str());
  WiFi.mode(WIFI_STA);
  setupUploads();
  setupPortal();
  wifiModeStart = millis();
  if (wifiManager.getWiFiIsSaved()) connectWifi();
  else openSetupPage();
}

void loopWifiMode() {
  BP32.update();
  BootPress press = readBootButton();
  if (press == BOOT_SHORT) leaveWifiMode("BOOT pressed");
  if (press == BOOT_LONG && wifiState != WIFI_SETUP_PAGE) openSetupPage();
  if (millis() - wifiModeStart > WIFI_MODE_MINUTES * 60000) leaveWifiMode("WiFi mode timed out");

  bool connected = WiFi.status() == WL_CONNECTED;
  switch (wifiState) {
    case WIFI_CONNECTING:
      if (connected) {
        wifiReady();
      } else if (millis() - wifiConnectStart > WIFI_CONNECT_TIMEOUT_MS) {
        // After a lost connection keep trying, the network itself is right
        if (wifiWasConnected) connectWifi();
        else openSetupPage();
      }
      break;
    case WIFI_SETUP_PAGE:
      wifiManager.process();
      if (wifiManager.getConfigPortalActive()) break;
      if (WiFi.status() == WL_CONNECTED) wifiReady();
      else leaveWifiMode("Setup page closed");
      break;
    case WIFI_READY:
      if (connected) {
        ArduinoOTA.handle();  // stays in here during an upload, then restarts
      } else {
        ArduinoOTA.end();
        connectWifi();
      }
      break;
    case WIFI_UPLOADING: break;
  }
  delay(2);
}

// ---------- Protection ----------

bool controlsReleased(ControllerPtr ctl) {
  if (abs(ctl->axisY()) > 31 || ctl->brake() > 40 || ctl->throttle() > 40) return false;
  return !ctl->l1() && !ctl->l2() && !ctl->r1() && !ctl->r2() && !ctl->a() && !ctl->y();
}

// Counts the messages in every LINK_CHECK_MS. Too few: motors off until the link is good again.
void updateLinkCheck() {
  if (!controller) {
    linkWeak = waitForNeutral = true;
    linkMessages = 0;
    linkCheckStart = millis();
    return;
  }
  unsigned long elapsed = millis() - linkCheckStart;
  if (elapsed < LINK_CHECK_MS) return;
  int perSecond = linkMessages * 1000 / elapsed;
  linkMessages = 0;
  linkCheckStart = millis();

  bool weak = perSecond < MIN_MESSAGES_PER_SECOND;
  if (weak == linkWeak) return;
  linkWeak = weak;
  if (weak) {
    waitForNeutral = true;
    stopAllMotors();
    logEvent("Weak connection, motors stopped (%d msg/s)", perSecond);
  } else {
    logEvent("Connection good (%d msg/s)%s", perSecond, controlsReleased(controller) ? "" : ", let go of the sticks and buttons first");
  }
}

// Called by a timer that keeps running when loop() hangs. The motors would keep their last
// speed otherwise.
void stopIfFrozen() {
  unsigned long last = lastLoopTime;  // read first, loop() can change it at any moment
  if (millis() - last < FREEZE_STOP_MS) return;
  wasFrozen = true;
  for (const Motor *motor : motors) setMotor(*motor, 0);
  setBeeper(false);
}

// Called from loop(), because the restart watches the task that calls it
void startFreezeProtection() {
  freezeProtection = true;
  lastLoopTime = millis();
  freezeCheck.attach_ms(50, stopIfFrozen);
  esp_task_wdt_init(FREEZE_RESTART_SECONDS, true);
  esp_task_wdt_add(nullptr);
}

// ---------- Setup and loop ----------

void setup() {
  setupMotorPins();  // first, so nothing moves while starting up
  pinMode(LT1, OUTPUT);
  pinMode(LT2, OUTPUT);
  pinMode(LT3, OUTPUT);
  pinMode(bootButtonPin, INPUT_PULLUP);
  Serial.begin(115200);

  loaderName = makeName();
  settings.begin("loader", false);
  wifiMode = settings.getBool("wifi", false);
  if (wifiMode) {
    settings.putBool("wifi", false);  // the next start is a normal one
    startWifiMode();
    return;
  }

  bleLogQueue = xQueueCreate(40, BLE_LOG_LINE);
  logEvent("%s, built %s %s, start reason: %s", SKETCH_NAME, __DATE__, __TIME__, resetReason());
  logEvent("Name for WiFi and Bluetooth: %s", loaderName.c_str());

  steeringTrim = savedTrim = settings.getInt("trim", 0);
  setupMotorPwm();

  BP32.setup(&onConnectedController, &onDisconnectedController);
  BP32.enableVirtualDevice(false);
  BP32.enableNewBluetoothConnections(true);
  // Strongest Bluetooth signal. A controller that doesn't hear the answers repeats its messages.
  if (esp_bredr_tx_power_set(ESP_PWR_LVL_P9, ESP_PWR_LVL_P9) != ESP_OK) logEvent("Bluetooth power not changed");
  startBleLog(loaderName);

  setupSteering();
  moveCoupler(COUPLER_LOCKED);
  lastDriveUpdate = millis();
}

void loop() {
  if (wifiMode) {
    loopWifiMode();
    return;
  }

  if (!freezeProtection) startFreezeProtection();
  lastLoopTime = millis();
  esp_task_wdt_reset();
  if (wasFrozen) {
    wasFrozen = false;
    stopAllMotors();
    logEvent("The program was frozen, motors stopped");
  }

  BP32.update();
  if (controller && controller->isConnected() && controller->hasData() && controller->isGamepad()) {
    longestGap = max(longestGap, millis() - lastInputTime);
    lastInputTime = millis();
    controllerBattery = min(controller->battery() * 2 / 5, 100);  // a PS4 controller sends 1 to 251
    messageCount++;
    linkMessages++;
    signalLost = false;
    if (!linkWeak && controlsReleased(controller)) waitForNeutral = false;
    if (!waitForNeutral) processGamepad(controller);
  }

  if (!signalLost && (!controller || millis() - lastInputTime > SIGNAL_TIMEOUT_MS)) {
    logEvent("Signal lost, motors stopped");
    signalLost = true;
    stopAllMotors();
  }

  updateLinkCheck();
  updateDrive();
  updateBeeper();
  updateSteering();
  updateLights();
  updateCoupler();
  updateTrimStorage();
  updateBootButton();
  updateBatteryWarning();
  updateRumble();
  updateStatusLog();
  delay(1);
}
