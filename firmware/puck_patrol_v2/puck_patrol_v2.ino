// ESP32 SONAR PUCK PATROL v2 (clockwise track, 3 IR sensors, 1 right-side HC-SR04)
//
// 1. FOLLOW : PID keeps the middle IR sensor on the edge of the black tape.
// 2. DETECT : the right sonar sees a puck several times in a row, then the car stops
//             and checks again with the motors off (motor noise looks like a puck).
// 3. COLLECT: back up, turn towards the puck, push it across to the line, rejoin.
// 4. DELIVER: follow the line with gentle turns so the puck stays in the hook.
// 5. FINISH : stop at the goal after a lap in which no new puck was found.
//
// Commands (Wi-Fi log window or Serial Monitor at 115200): r = run, s = stop.
// While stopped, drive by hand: f = forward, b = back, a = turn left, d = turn right (arrow keys in the window).
// l = switch between the two ways back to the line with a puck: straight across, or curving left.

#include <WiFi.h>
#include <ArduinoOTA.h>
#include <lwip/sockets.h>
#include <esp_timer.h>
#include "wifi_secret.h"  // WIFI_SSID and WIFI_PASSWORD

enum class Mode { LINE_ONLY, FULL_MISSION };
constexpr Mode ACTIVE_MODE = Mode::FULL_MISSION;
constexpr const char* WIFI_HOSTNAME = "puck-bot";

// ============================================================================
//  1. Pins, car measurements and tuning values
// ============================================================================
namespace Pins {
  constexpr int ENA = 14, IN1 = 27, IN2 = 26;                 // Left motor
  constexpr int IN3 = 25, IN4 = 33, ENB = 32;                 // Right motor
  constexpr int IR_LEFT = 13, IR_CENTER = 35, IR_RIGHT = 34;  // Black = HIGH
  constexpr int TRIG_RIGHT = 22, ECHO_RIGHT = 23;
  constexpr int STATUS_LED = 2;
  constexpr int BOOT_BUTTON = 0;  // Button on the ESP32 board: start and stop
}

// Distances in cm, measured from the middle of the back axle.
namespace Car {
  constexpr float HALF_TRACK = 6.0f;     // Half the distance between the back wheels
  constexpr float SONAR_X = 6.0f;        // Right sonar: to the right of the centre line
  constexpr float SONAR_Y = 10.0f;       // Right sonar: in front of the axle
  constexpr float PUCK_RADIUS = 3.2f;    // Cup radius at sonar height
  constexpr float PUCK_IN_HOOK = 24.0f;  // Axle to the puck centre when it sits in the hook
  constexpr float HOOK_CLEAR = 34.0f;    // Puck must be this far away before turning
}

namespace Speed {  // Measured on the floor
  constexpr float FWD_CM_S = 23.0f;   // At DRIVE_PWM
  constexpr float REV_CM_S = 31.0f;   // At REVERSE_PWM
  constexpr float PIVOT_DEG_S = 110.0f; // At TURN_PWM, one wheel turning
  constexpr float PUCK_PIVOT_DEG_S = 70.0f;  // The same with a puck in the hook
}

namespace Tune {
  // PID line following (error in cm, output in PWM)
  constexpr float KP = 40.0f;
  constexpr float KI = 25.0f;
  constexpr float KD = 0.5f;
  constexpr int BASE_PWM = 190;
  constexpr int MAX_PWM = 225;

  // Fixed moves
  constexpr int START_MS = 80;      // Time the motors need to get the parked car moving
  constexpr int PIVOT_START_MS = 100;  // Extra time for a turn that starts from standstill
  constexpr int DRIVE_PWM = 205;
  constexpr int REVERSE_PWM = 215;
  constexpr int TURN_PWM = 215;
  constexpr float CROSS_MAX_CM = 8.0f;  // Drive over the new line until all sensors are past it, at most this far
  constexpr unsigned long CROSS_TURN_MS = 300;  // Turn at least this long before looking for the line again
  constexpr int NUDGE_MS = 450;     // Bend right after catching the puck, to meet the next line at an angle
  constexpr int CURVE_MS = 400;     // Gentle curve onto the line before spinning on the spot
  constexpr unsigned long LOOK_MS = 700;        // Line lost this long without a puck: look around
  constexpr int LOOK_PWM = 255;                 // Full power: from standstill the taped front wheel holds it back
  constexpr unsigned long LOOK_ON_MS = 400;     // Turn further to the same side
  constexpr unsigned long LOOK_PUCK_MS = 7000;    // With a puck: turn with one wheel for this long first
  constexpr unsigned long LOOK_ON_PUCK_MS = 1000;  // The same with a puck, which makes turning slower
  constexpr unsigned long LOOK_BACK_MS = 1500;  // Then to the other side
  constexpr unsigned long PUSH_MS = 1300;  // Driving to a line longer than this: probably held up, push harder
  constexpr unsigned long HELD_UP_MS = 1000;  // The same while following the line with a puck
  constexpr int STUCK_MS = 2000;    // Turning longer than this without finding the line: probably stuck
  constexpr float UNSTICK_CM = 4.0f;  // Back up this far off the edge of the paper, then turn again
  constexpr int PUCK_TURN_PWM = 255;  // A puck in the hook makes turning about half as fast
  constexpr int SPIN_PWM = 220;     // Both wheels, turning on the spot to find the line
  constexpr int ARC_PWM = 235;      // Outer wheel while carrying a puck through a turn
  constexpr int ARC_INNER_PWM = 150;  // Inner wheel, pulsed for a gentle turn
  constexpr float LEFT_EXTRA_DEG = 20.0f;  // Curving left: past straight ahead, so the car meets its line
  constexpr unsigned long RIGHT_ONLY_MS = 2000;  // After curving left: look for a lost line only on the right
  constexpr float STEEP_CM = 6.0f;  // Curving left: right sensor on the line within this distance = line straight ahead
  constexpr float TAPE_DEG = 14.0f; // The left IR reaches the tape after turning this far off the line

  // Puck detection (distance thresholds in cm)
  constexpr int PUCK_MIN_CM = 2;
  constexpr int PUCK_MAX_CM = 14;
  constexpr int HITS_MOVING = 3;    // Matching readings needed while driving
  constexpr int QUIET_MS = 6;       // Motors off before each ping
  constexpr int HITS_STOPPED = 3;   // Good readings needed out of 8 with the motors off
  constexpr int SAME_PUCK_CM = 5;   // Readings in a row must agree this closely

  // Goal
  constexpr int GOAL_TICKS = 4;                 // 20 ms of all-black
  constexpr unsigned long GOAL_MUTE_MS = 3500;  // Ignore the bar we have just left
  constexpr float DROP_DEG = 35.0f;             // Swing left far enough that the next lap misses the puck
  constexpr unsigned long DROP_MAX_MS = 1200;   // Never swing left longer than this
  constexpr float DROP_OUT_CM = 5.0f;           // Push the puck this far away, but keep the wheels on the board
  constexpr float DROP_BACK_CM = 13.0f;         // Back out this much further than it drove in
  constexpr int LEAVE_PWM = 235;                // Turning back after a drop
  constexpr unsigned long LEAVE_MS = 300;       // Turn back this long after a usual swing, a little past straight ahead
  constexpr float PASS_BAR_CM = 23.0f;          // Then drive this far without looking, to get past the bar

  constexpr unsigned long MANUAL_MS = 300;      // Driving by hand: one key press moves the car this long

  constexpr unsigned long LOOP_MS = 5;
  constexpr unsigned long PING_MS = 50;
  constexpr unsigned long LOG_MS = 200;
}

// ============================================================================
//  2. Types and state
// ============================================================================
struct Line {
  bool left, center, right;
  bool any() const { return left || center || right; }
  bool all() const { return left && center && right; }
};

enum class State { SEARCH, DELIVER, DONE };

struct LogPrint : public Print {  // Prints to USB and to the Wi-Fi window
  char buf[160];
  size_t len = 0;
  size_t write(uint8_t b) override;
};

WiFiServer logServer(23);
WiFiClient logClient;
LogPrint Log;

State state = State::SEARCH;
bool stopped = true;           // Always wait for 'r'
bool startRequested = false;
bool returnLeft = true;        // Way back to the line with a puck: true = curve left, false = straight across
int manualLeft = 0, manualRight = 0;  // Driving by hand from the laptop
unsigned long manualUntil = 0;
bool sonarWorks = false;
bool puckThisLap = false;
unsigned long dropExtraMs = 0;  // How much longer than usual the last swing at the goal took
bool wifiReady = false;
int pucksDelivered = 0;
int leftPwm = 0, rightPwm = 0;
int lineSide = 1;              // Side of the middle sensor where the line is: +1 right, -1 left
int goalTicks = 0;
int puckHits = 0, lastPuckCm = 0, sonarCm = -1;
float pidError = 0, pidIntegral = 0;
unsigned long goalMuteUntil = 0, sonarMuteUntil = 0, lineOnRightUntil = 0;
unsigned long onBarUntil = 0;
unsigned long lostSince = 0, lastPingMs = 0, lastLogMs = 0;

volatile unsigned long trigUs = 0, riseUs = 0, pulseUs = 0;
volatile bool echoReady = false;

size_t LogPrint::write(uint8_t b) {
  Serial.write(b);
  buf[len++] = (char)b;
  if (b == '\n' || len >= sizeof(buf)) {
    // Never wait for the Wi-Fi: logClient.write() can block for seconds on a weak signal while the
    // motors keep running. If the line can't be sent right now, it is skipped.
    if (logClient && logClient.connected()) send(logClient.fd(), buf, len, MSG_DONTWAIT);
    len = 0;
  }
  return 1;
}

// ============================================================================
//  3. Sensors
// ============================================================================
Line readLine() {
  return { digitalRead(Pins::IR_LEFT) == HIGH, digitalRead(Pins::IR_CENTER) == HIGH, digitalRead(Pins::IR_RIGHT) == HIGH };
}

// A hardware timer checks the line sensors 1000 times a second and remembers when each one last saw
// black. The main code can pause for a moment (Wi-Fi, log), and then 2 cm of tape is easily missed.
volatile uint32_t blackMs[3] = { 0, 0, 0 };  // Left, center, right

void sampleLine(void*) {
  uint32_t now = esp_timer_get_time() / 1000;
  Line l = readLine();
  if (l.left)   blackMs[0] = now;
  if (l.center) blackMs[1] = now;
  if (l.right)  blackMs[2] = now;
}

bool rightBlackSince(unsigned long t) { return blackMs[2] >= t; }
bool anyBlackSince(unsigned long t) { return blackMs[0] >= t || blackMs[1] >= t || blackMs[2] >= t; }

void startLineSampler() {
  esp_timer_create_args_t args = {};
  args.callback = sampleLine;
  args.name = "line";
  esp_timer_handle_t timer;
  esp_timer_create(&args, &timer);
  esp_timer_start_periodic(timer, 1000);
}

// Keeps the first real pulse after each ping. Short spikes and late pulses are noise.
void IRAM_ATTR onEcho() {
  unsigned long now = micros();
  if (digitalRead(Pins::ECHO_RIGHT) == HIGH) {
    riseUs = now;
  } else if (riseUs != 0) {
    if (!echoReady && now - riseUs >= 100 && riseUs - trigUs < 1500) { pulseUs = now - riseUs; echoReady = true; }
    riseUs = 0;
  }
}

void sendPing() {
  digitalWrite(Pins::TRIG_RIGHT, HIGH); delayMicroseconds(10); digitalWrite(Pins::TRIG_RIGHT, LOW);
  noInterrupts(); trigUs = micros(); riseUs = 0; echoReady = false; interrupts();
}

int echoToCm() { return echoReady ? (int)(pulseUs * 0.01715f) : -1; }

bool isPuck(int cm) { return cm >= Tune::PUCK_MIN_CM && cm <= Tune::PUCK_MAX_CM; }

// While driving: returns the distance once enough readings agree, otherwise -1.
// The motors are switched off for about 10 ms around each ping. The car keeps rolling, but the
// electrical noise stops and the supply voltage recovers, so the sonar can hear the echo.
int detectPuckMoving() {
  unsigned long now = millis();
  if (now - lastPingMs < Tune::PING_MS || digitalRead(Pins::ECHO_RIGHT) == HIGH) return -1;
  lastPingMs = now;

  int left = leftPwm, right = rightPwm;
  setMotors(0, 0);
  delay(Tune::QUIET_MS);
  sendPing();
  for (int i = 0; i < 60 && !echoReady; i++) delayMicroseconds(50);  // 3 ms, enough for about 40 cm
  setMotors(left, right);

  sonarCm = echoToCm();
  bool same = puckHits == 0 || abs(sonarCm - lastPuckCm) <= Tune::SAME_PUCK_CM;
  if (isPuck(sonarCm) && same && now > sonarMuteUntil) { puckHits++; lastPuckCm = sonarCm; }
  else if (puckHits > 0) puckHits--;                          // One missed echo does not lose the puck
  if (puckHits < Tune::HITS_MOVING) return -1;
  puckHits = 0;
  return lastPuckCm;
}

// With the motors off there is no noise, so these readings can be trusted.
int measurePuckStopped() {
  int good[8], count = 0;
  for (int i = 0; i < 8; i++) {
    delay(55);
    sendPing();
    delay(10);
    int cm = echoToCm();
    if (isPuck(cm)) good[count++] = cm;
  }
  if (count < Tune::HITS_STOPPED) return -1;
  for (int i = 1; i < count; i++)  // Sort and use the middle value
    for (int j = i; j > 0 && good[j] < good[j - 1]; j--) { int t = good[j]; good[j] = good[j - 1]; good[j - 1] = t; }
  return good[count / 2];
}

// While parked: keeps the distance in the log live, so the sensor can be tested by hand.
// -1 = no echo, -2 = the Echo wire is stuck high.
void updateSonarParked() {
  if (millis() - lastPingMs < 150) return;
  lastPingMs = millis();
  if (digitalRead(Pins::ECHO_RIGHT) == HIGH) { sonarCm = -2; return; }
  sendPing();
  delay(25);
  sonarCm = echoToCm();
}

// A working HC-SR04 always answers a ping, even with nothing in front of it.
bool checkSonar() {
  int answers = 0;
  for (int i = 0; i < 5; i++) {
    sendPing();
    delay(5);
    unsigned long t0 = millis();
    while (!echoReady && riseUs != 0 && millis() - t0 < 250) delay(1);
    if (echoReady) answers++;
    delay(40);
  }
  return answers >= 3;
}

bool goalReached(const Line& l) {
  if (millis() < goalMuteUntil || !l.all()) { goalTicks = 0; return false; }
  return ++goalTicks >= Tune::GOAL_TICKS;
}

// ============================================================================
//  4. Motors
// ============================================================================
void driveMotor(int inA, int inB, int en, int pwm) {
  digitalWrite(inA, pwm > 0 ? HIGH : LOW);
  digitalWrite(inB, pwm < 0 ? HIGH : LOW);
  analogWrite(en, abs(pwm));
}

void setMotors(int left, int right) {
  leftPwm = constrain(left, -255, 255);
  rightPwm = constrain(right, -255, 255);
  driveMotor(Pins::IN1, Pins::IN2, Pins::ENA, leftPwm);
  driveMotor(Pins::IN3, Pins::IN4, Pins::ENB, rightPwm);
}

void brake() {
  digitalWrite(Pins::IN1, HIGH); digitalWrite(Pins::IN2, HIGH); analogWrite(Pins::ENA, 255);
  digitalWrite(Pins::IN3, HIGH); digitalWrite(Pins::IN4, HIGH); analogWrite(Pins::ENB, 255);
  delay(75);
  setMotors(0, 0);
  delay(45);
}

// Waits while still listening for 's'. Returns false if the car was stopped.
bool waitMs(unsigned long ms) {
  unsigned long t0 = millis();
  do {
    readCommands();
    if (stopped) { setMotors(0, 0); return false; }
    delay(2);
  } while (millis() - t0 < ms);
  return true;
}

// Fixed move with a soft start, so the power bank voltage does not drop.
bool moveFor(int left, int right, unsigned long ms) {
  for (int part = 5; part < 10; part++) { setMotors(left * part / 10, right * part / 10); delay(25); }
  setMotors(left, right);
  bool ok = waitMs(ms + Tune::START_MS);
  brake();
  return ok;
}

// Inner wheel for turns with a puck: short pulses, on for a quarter of the time. Fully stopped
// swings the hook too sharply; running half the time makes the curve so wide the car leaves the paper.
int gentleInner() { return (millis() / 30) % 4 == 0 ? Tune::ARC_INNER_PWM : 0; }

bool backCm(float cm) { return moveFor(-Tune::REVERSE_PWM, -Tune::REVERSE_PWM, cm / Speed::REV_CM_S * 1000); }

// ============================================================================
//  5. PID line following
// ============================================================================
void resetPid() { pidError = 0; pidIntegral = 0; lostSince = 0; }

// How far the line is from where we want it, in cm. Positive = steer right.
// The tape (2 cm) is narrower than the gaps between the sensors (4 and 3.5 cm), so the
// middle sensor follows the EDGE of the tape: on black steer slightly away, on white steer back.
float lineError(const Line& l) {
  if (l.any()) lostSince = 0;

  // Leaving the goal bar: its ragged edges look like a line on the wrong side, so drive
  // straight until the bar is well behind, then expect the line on the right again.
  if (l.all() || (millis() < goalMuteUntil && l.left && l.right)) onBarUntil = millis() + 250;
  if (millis() < onBarUntil) { lineSide = 1; lostSince = 0; return 0; }

  if (l.right) { lineSide = 1;  return l.center ? 2.0f : 3.5f; }
  // Just after coming from the inside of the track, the left sensor touches the line first. That does
  // not mean "steer left", which would lead off the paper: cross it, then the line is on the right.
  if (l.left && millis() < lineOnRightUntil) { lineSide = 1; return 0; }
  if (l.left)  { lineSide = -1; return l.center ? -2.0f : -4.0f; }
  if (l.center) return -0.8f * lineSide;

  // No sensor sees the line: it is in the gap on lineSide. Steer harder the longer it is lost.
  // Just after coming from the inside of the track, a lost line can only be on the right.
  if (millis() < lineOnRightUntil) lineSide = 1;
  if (lostSince == 0) lostSince = millis();
  float lostSec = (millis() - lostSince) / 1000.0f;
  return lineSide * min(1.0f + 8.0f * lostSec, 4.0f);
}

void followLine(const Line& l) {
  constexpr float DT = Tune::LOOP_MS / 1000.0f;
  float previous = pidError;
  pidError += 0.3f * (lineError(l) - pidError);               // Smooth the on/off sensor steps
  pidIntegral = constrain(pidIntegral + pidError * DT, -1.5f, 1.5f);
  float derivative = (pidError - previous) / DT;
  float out = Tune::KP * pidError + Tune::KI * pidIntegral + Tune::KD * derivative;

  // The inner wheel slows down (never backwards, or the puck slips out); the outer speeds up a little.
  int inner = max(0, (int)(Tune::BASE_PWM - fabsf(out)));
  int outer = min(Tune::MAX_PWM, (int)(Tune::BASE_PWM + fabsf(out) * 0.3f));
  if (inner < 110) inner = 0;                                 // Too weak to turn the wheel anyway

  // The line sensors normally change several times a second. No change for a while means the car is
  // probably held up, for example by thick tape: push harder. With a puck that happens more easily.
  static int lastPattern = -1;
  static unsigned long patternSince = 0;
  int pattern = l.left * 4 + l.center * 2 + l.right;
  if (pattern != lastPattern) { lastPattern = pattern; patternSince = millis(); }
  unsigned long heldMs = millis() - patternSince;
  // Pushing alone does not help, for example with a wheel against a cup: rock free, always forward.
  // Not on white: there the car is turning to find the line.
  if (heldMs > 3 * Tune::HELD_UP_MS && l.any()) {
    int phase = (heldMs / 350) % 3;
    setMotors(phase == 2 ? 0 : 255, phase == 1 ? 0 : 255);
    sonarMuteUntil = max(sonarMuteUntil, millis() + 100);
    return;
  }
  if (heldMs > (state == State::DELIVER ? Tune::HELD_UP_MS : 2 * Tune::HELD_UP_MS)) {
    outer = 255;
    if (inner > 0) inner = 240;
    sonarMuteUntil = max(sonarMuteUntil, millis() + 100);     // Pings switch the motors off for a moment
  }

  // Line lost: turn on the spot, first further to the side where the line should be,
  // then all the way to the other side, in case it was on that side after all.
  unsigned long lostMs = lostSince == 0 ? 0 : millis() - lostSince;
  // With a puck this is the last resort: both wheels against each other make the car creep back, and
  // the puck slips out of the open hook. So first keep turning with one wheel, at full power.
  bool withPuck = state == State::DELIVER;
  unsigned long lookMs = withPuck ? Tune::LOOK_PUCK_MS : Tune::LOOK_MS;
  unsigned long lookOnMs = withPuck ? Tune::LOOK_ON_PUCK_MS : Tune::LOOK_ON_MS;
  if (withPuck && lostMs > Tune::LOOK_MS && lostMs <= lookMs) { outer = Tune::PUCK_TURN_PWM; inner = 0; }
  if (lostMs > lookMs && lostMs <= lookMs + lookOnMs + Tune::LOOK_BACK_MS) {
    int side = lostMs <= lookMs + lookOnMs ? lineSide : -lineSide;
    setMotors(side * Tune::LOOK_PWM, -side * Tune::LOOK_PWM);
    sonarMuteUntil = millis() + 300;
    return;
  }

  // Still lost: more power, and a growing spiral until it is found again.
  unsigned long patience = lookMs + lookOnMs + Tune::LOOK_BACK_MS;
  if (lostSince != 0 && millis() - lostSince > patience) {
    outer = 250;
    inner = min(200, 130 + (int)(millis() - lostSince - patience) / 40);
  }
  if (out > 0) setMotors(outer, inner);
  else         setMotors(inner, outer);
}

// ============================================================================
//  6. Collect and deliver
// ============================================================================
// The line in front is under the sensors: cross it and turn right onto it.
// Straight on towards a line that should be close. Taking longer than usual means the car is held up,
// for example by thick tape: first full power, then one wheel at a time. Always forward, so a puck
// stays in the hook.
void driveToLine(unsigned long ms) {
  if (ms < Tune::PUSH_MS)            setMotors(Tune::DRIVE_PWM, Tune::DRIVE_PWM);
  else if (ms < Tune::PUSH_MS + 700) setMotors(255, 255);
  else if ((ms / 300) % 2 == 0)      setMotors(255, 0);
  else                               setMotors(0, 255);
}

// touchedMs: when the first sensor reached the line. withPuck: the hook is open in front, so the car
// must never back up, or the puck stays behind.
void turnOntoLine(unsigned long touchedMs, bool withPuck) {
  // Cross the line until all sensors are past it. The car often arrives at an angle, so the left
  // sensor crosses first and the right one last. Turning before the right sensor is across can miss
  // the line and send the car around the track the wrong way.
  setMotors(Tune::DRIVE_PWM, Tune::DRIVE_PWM);
  int white = 0;
  while (!(rightBlackSince(touchedMs) && white >= 3) && millis() - touchedMs < Tune::CROSS_MAX_CM / Speed::FWD_CM_S * 1000) {
    if (!waitMs(Tune::LOOP_MS)) return;
    white = readLine().any() ? 0 : white + 1;
  }

  // Then curve right. The sensors come back to the line from the outside as the car lines up. One
  // wheel can get stuck at the edge of the paper, so after a while both wheels turn on the spot.
  unsigned long t0 = millis();
  white = 0;
  Line l = readLine();
  unsigned long spinStart = t0;
  while (millis() - t0 < 8000) {
    if (!withPuck && millis() - spinStart > Tune::STUCK_MS) {  // Normally takes 0.6-1.5 s
      Log.println(">>> Stuck? Backing up a little");
      if (!backCm(Tune::UNSTICK_CM)) return;
      spinStart = millis();
    }
    if (millis() - t0 < Tune::CURVE_MS) setMotors(Tune::ARC_PWM, gentleInner());
    else if (withPuck) setMotors(Tune::PUCK_TURN_PWM, 0);     // Both wheels would creep back, away from the puck
    else setMotors(Tune::SPIN_PWM, -Tune::SPIN_PWM);
    if (!waitMs(Tune::LOOP_MS)) return;
    l = readLine();
    if (white < 5) white = l.any() ? 0 : white + 1;
    else if (l.any() && !l.all() && millis() - t0 > Tune::CROSS_TURN_MS) break;
  }
  Log.print(">>> Turned onto the line after "); Log.print((int)(millis() - t0)); Log.println("ms");
  lineSide = l.left ? -1 : 1;
  resetPid();
  goalMuteUntil = millis() + 400;                             // Get straight on the line first
}

// Drives through the puck until the next line is under the car, crosses it and turns right onto it.
void rejoinLine(float puckCm) {
  Log.println(">>> Driving into the puck");
  setMotors(Tune::DRIVE_PWM, Tune::DRIVE_PWM);
  unsigned long t0 = millis();
  unsigned long puckMs = puckCm / Speed::FWD_CM_S * 1000;     // Time to reach the puck
  int corrections = 0;
  unsigned long lastLook = t0;
  while (millis() - t0 < 5000) {
    if (!waitMs(Tune::LOOP_MS)) return;
    bool black = anyBlackSince(lastLook);
    lastLook = millis();
    if (millis() - t0 > puckMs) {
      if (black) break;                                       // This is the line on the other side
      // The puck is in the hook: nudge right for a moment, so the car meets the line at an angle.
      bool nudge = millis() - t0 < puckMs + Tune::NUDGE_MS;
      setMotors(Tune::DRIVE_PWM, nudge ? gentleInner() : Tune::DRIVE_PWM);
    } else if (black) {                                       // Still the old line: not turned enough
      setMotors(Tune::TURN_PWM, 0);
      corrections++;
    } else {
      setMotors(Tune::DRIVE_PWM, Tune::DRIVE_PWM);
    }
  }
  Log.print(">>> Extra right turn: "); Log.print(corrections * (int)Tune::LOOP_MS); Log.println("ms");
  Log.print(">>> Reached the line after "); Log.print((int)(millis() - t0)); Log.println("ms");

  turnOntoLine(lastLook, true);
}

// The other way back: catches the puck, then curves left to the line it came from. A smaller turn
// than going across, and it stays away from the other pucks inside the track.
void rejoinLeft(float puckCm, float deg) {
  Log.println(">>> Driving into the puck, then back to the left");
  setMotors(Tune::DRIVE_PWM, Tune::DRIVE_PWM);
  unsigned long puckMs = (puckCm + 2) / Speed::FWD_CM_S * 1000;
  unsigned long t0 = millis(), last = t0, driven = 0;
  while (driven < puckMs && millis() - t0 < 5000) {
    if (!waitMs(Tune::LOOP_MS)) return;
    unsigned long now = millis();
    if (readLine().any()) {                                   // Still the old line: not turned enough
      setMotors(Tune::TURN_PWM, 0);
    } else {
      setMotors(Tune::DRIVE_PWM, Tune::DRIVE_PWM);
      driven += now - last;
    }
    last = now;
  }

  // Turn left past straight ahead, with one wheel only: the same move that turns well at the goal,
  // also with a puck. A gentle curve hardly turns the car. Then drive straight until the line.
  // If the line passes under the sensors during the turn, the car is already there.
  setMotors(0, Tune::PUCK_TURN_PWM);
  unsigned long turnMs = (deg + Tune::LEFT_EXTRA_DEG) / Speed::PUCK_PIVOT_DEG_S * 1000 + Tune::START_MS;
  t0 = millis();
  unsigned long lastLook = t0;
  while (millis() - t0 < 5000 && !anyBlackSince(lastLook)) {
    if (millis() - t0 >= turnMs) driveToLine(millis() - t0 - turnMs);
    lastLook = millis();
    if (!waitMs(Tune::LOOP_MS)) return;
  }
  setMotors(Tune::DRIVE_PWM, Tune::DRIVE_PWM);
  unsigned long touchedMs = lastLook;
  Log.print(">>> Back on the line after "); Log.print((int)(millis() - t0)); Log.println("ms");

  // Which line is this? With a puck the car sometimes hardly turns left and meets the top line
  // instead of the left one. The top line is straight ahead, so the right sensor reaches it almost
  // together with the left one: cross it and turn right. The left line comes in at a small angle,
  // so the right sensor stays white: just start following.
  while (!rightBlackSince(touchedMs) && millis() - touchedMs < Tune::STEEP_CM / Speed::FWD_CM_S * 1000) {
    if (!waitMs(Tune::LOOP_MS)) return;
  }
  if (rightBlackSince(touchedMs)) {
    Log.println(">>> This line is straight ahead: crossing it");
    turnOntoLine(touchedMs, true);
    return;
  }
  t0 = millis();
  while (millis() - t0 < 500 && blackMs[1] < touchedMs) if (!waitMs(Tune::LOOP_MS)) return;
  lineSide = 1;
  resetPid();
  goalMuteUntil = millis() + 400;                             // Get straight on the line first
  lineOnRightUntil = millis() + Tune::RIGHT_ONLY_MS;
}

// Turns right on the right wheel. The front wheel drags, so time alone is unreliable: the left
// IR sensor tells us when the nose has swung TAPE_DEG off the line, and only the rest is timed.
// If the car was already past the tape after reversing, the whole turn is timed instead.
bool turnRightOffLine(float deg) {
  setMotors(Tune::TURN_PWM, 0);
  unsigned long t0 = millis();
  unsigned long wholeTurnMs = deg / Speed::PIVOT_DEG_S * 1000 + Tune::PIVOT_START_MS;
  bool wasWhite = false, seen = false;
  while (!seen && millis() - t0 < wholeTurnMs) {
    if (!waitMs(2)) return false;
    bool black = digitalRead(Pins::IR_LEFT) == HIGH;
    if (!black) wasWhite = true;
    seen = black && wasWhite;
  }
  Log.print(seen ? ">>> Left IR crossed the tape after " : ">>> Left IR missed the tape, waited ");
  Log.print((int)(millis() - t0)); Log.println("ms");
  unsigned long restMs = max(0.0f, deg - Tune::TAPE_DEG) / Speed::PIVOT_DEG_S * 1000;
  return seen ? waitMs(restMs) : true;
}

bool collectPuck(int cm) {
  float x = Car::SONAR_X + cm + Car::PUCK_RADIUS;             // Puck position from the axle
  float y = Car::SONAR_Y;
  float side = x - Car::HALF_TRACK;                           // The hook swings around the right wheel
  float yNeeded = side < Car::HOOK_CLEAR ? sqrtf(Car::HOOK_CLEAR * Car::HOOK_CLEAR - side * side) : y;
  float back = max(0.0f, yNeeded - y);

  // The turn swings around the right wheel, which also moves the car. Repeat to settle on the angle.
  float angle = 0;
  for (int i = 0; i < 5; i++) {
    angle = atan2f(x - Car::HALF_TRACK * (1 - cosf(angle)), y + back - Car::HALF_TRACK * sinf(angle));
  }
  float deg = angle * 180.0f / PI;

  Log.print(">>> PUCK at "); Log.print(cm); Log.print("cm: back "); Log.print(back, 0);
  Log.print("cm, turn "); Log.print(deg, 0); Log.println("deg");

  if (!backCm(back)) return false;
  if (!turnRightOffLine(deg)) return false;
  float distance = sqrtf(x * x + (y + back) * (y + back));
  float puckCm = max(5.0f, distance - Car::PUCK_IN_HOOK);
  if (returnLeft) rejoinLeft(puckCm, deg);
  else            rejoinLine(puckCm);
  return !stopped;
}

// Swings left and, with a puck, drives a bit off the track to leave it well beside the goal.
// Then backs out the same way, so the next lap can't pick the puck up again.
void dropPuck(bool carrying) {
  Log.println(">>> Dropping at the goal");
  // Time alone is unreliable: with a weak battery or a heavy puck the car hardly turns. So also
  // keep turning until the middle sensor has left the goal bar.
  setMotors(0, Tune::TURN_PWM);
  unsigned long t0 = millis();
  unsigned long usualMs = Tune::DROP_DEG / Speed::PIVOT_DEG_S * 1000 + Tune::START_MS;
  int white = 0;
  while (millis() - t0 < Tune::DROP_MAX_MS) {
    if (!waitMs(Tune::LOOP_MS)) return;
    white = readLine().center ? 0 : white + 1;
    if (millis() - t0 >= usualMs && white >= 3) break;
  }
  brake();
  unsigned long swingMs = millis() - t0;
  dropExtraMs = swingMs > usualMs ? swingMs - usualMs : 0;
  Log.print(">>> Turned away from the goal for "); Log.print((int)swingMs); Log.println("ms");
  float outCm = carrying ? Tune::DROP_OUT_CM : 0;
  if (carrying) {
    Log.println(">>> Pushing the puck away from the track");
    if (!moveFor(Tune::DRIVE_PWM, Tune::DRIVE_PWM, outCm / Speed::FWD_CM_S * 1000)) return;
  }
  if (!backCm(outCm + Tune::DROP_BACK_CM)) return;
}

void leaveGoal() {
  // The sensors cannot tell the goal bar from the line, and after backing up the line is almost
  // straight ahead. "Turn until black" therefore stops at once, still pointing at the puck. So turn
  // back by time. Not as long as the swing: that was slow with the puck, this is fast without.
  Log.println(">>> Leaving the goal: turning back");
  if (!moveFor(0, -Tune::LEAVE_PWM, Tune::LEAVE_MS + dropExtraMs / 4)) return;

  // The car now stands beside the line, on the inside of the track, with the puck well to the left.
  // Drive straight past the bar without looking, then on to the next line, and turn right onto it.
  Log.println(">>> Driving past the goal bar");
  setMotors(Tune::DRIVE_PWM, Tune::DRIVE_PWM);
  unsigned long t0 = millis(), lastLook = t0;
  unsigned long barMs = Tune::PASS_BAR_CM / Speed::FWD_CM_S * 1000 + Tune::START_MS;
  while (millis() - t0 < 4000) {
    if (!waitMs(Tune::LOOP_MS)) return;
    if (millis() - t0 > barMs && anyBlackSince(lastLook)) break;
    lastLook = millis();
  }
  unsigned long touchedMs = lastLook;
  Log.print(">>> Reached the line after "); Log.print((int)(millis() - t0)); Log.println("ms");
  turnOntoLine(touchedMs, false);
  goalMuteUntil = millis() + Tune::GOAL_MUTE_MS;
  sonarMuteUntil = millis() + 800;
}

// ============================================================================
//  7. Mission
// ============================================================================
void startRun() {
  state = State::SEARCH;
  onBarUntil = 0;
  pucksDelivered = 0; puckThisLap = false; puckHits = 0; goalTicks = 0;
  lineSide = 1;
  resetPid();
  digitalWrite(Pins::STATUS_LED, LOW);
  sonarWorks = checkSonar();
  Log.println(returnLeft ? ">>> Way back: curve left" : ">>> Way back: straight across");
  Log.println(sonarWorks ? ">>> RUN: right sonar OK" : ">>> RUN: RIGHT SONAR NOT ANSWERING, line following only");
  delay(150);                      // Let the log line reach the laptop before the motors start
  for (int pwm = 110; pwm < Tune::BASE_PWM; pwm += 10) { setMotors(pwm, pwm); delay(20); }  // Soft start
  goalMuteUntil = millis() + Tune::GOAL_MUTE_MS;
  sonarMuteUntil = millis() + 500;
}

void finish() {
  setMotors(0, 0);
  state = State::DONE;
  stopped = true;
  digitalWrite(Pins::STATUS_LED, HIGH);
  Log.print(">>> FINISHED. Side pucks delivered: "); Log.println(pucksDelivered);
}

void missionTick() {
  Line l = readLine();

  if (goalReached(l)) {
    goalTicks = 0;
    brake();
    if (ACTIVE_MODE == Mode::LINE_ONLY) { finish(); return; }
    // A whole lap without a new puck: just stop. Swinging left here would hit the delivered ones.
    if (state == State::SEARCH && !puckThisLap) { finish(); return; }
    if (state == State::DELIVER) pucksDelivered++;
    dropPuck(state == State::DELIVER);  // Without a puck: a short version, in case one was pushed along
    if (stopped) return;
    if (!puckThisLap) { finish(); return; }
    puckThisLap = false;
    state = State::SEARCH;
    leaveGoal();
    return;
  }

  followLine(l);

  if (ACTIVE_MODE == Mode::FULL_MISSION && sonarWorks && state == State::SEARCH
      && millis() > sonarMuteUntil && detectPuckMoving() > 0) {
    brake();
    int cm = measurePuckStopped();
    if (cm < 0) {
      Log.println(">>> False alarm (motor noise)");
      sonarMuteUntil = millis() + 700;
    } else {
      puckThisLap = true;
      if (collectPuck(cm)) state = State::DELIVER;
    }
    resetPid();
  }
}

void logStatus() {
  if (millis() - lastLogMs < Tune::LOG_MS) return;
  lastLogMs = millis();
  Line l = readLine();
  Log.print("["); Log.print(millis() / 1000.0f, 1); Log.print("s] ");
  Log.print(stopped ? "STOP" : state == State::SEARCH ? "SRCH" : "DLVR");
  Log.print(" | IR:"); Log.print((int)l.left); Log.print((int)l.center); Log.print((int)l.right);
  Log.print(" | R:"); Log.print(sonarCm); Log.print("cm | E:"); Log.print(pidError, 1);
  Log.print(" | M:"); Log.print(leftPwm); Log.print("/"); Log.print(rightPwm);
  Log.print(" | Deliv:"); Log.println(pucksDelivered);
}

// ============================================================================
//  8. Wi-Fi, commands and entry points
// ============================================================================
// Tells a power problem (BROWNOUT) apart from a program crash.
const char* restartReason() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:  return "power on";
    case ESP_RST_EXT:      return "reset button";
    case ESP_RST_SW:       return "new code or software restart";
    case ESP_RST_BROWNOUT: return "BROWNOUT: battery voltage dropped";
    case ESP_RST_PANIC:    return "CRASH in the program";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:      return "WATCHDOG: program got stuck";
    default:               return "unknown";
  }
}

// Starts the log window and wireless updates. Also called later if the Wi-Fi joins slowly.
void startWiFiServices() {
  wifiReady = true;
  logServer.begin();
  ArduinoOTA.setHostname(WIFI_HOSTNAME);
  ArduinoOTA.onStart([]() { stopped = true; setMotors(0, 0); });
  ArduinoOTA.begin();
  Log.print("Wi-Fi ready: puck-bot.local  (or nc "); Log.print(WiFi.localIP()); Log.println(" 23)");
}

void setupWiFi() {
  Log.print("Connecting to Wi-Fi "); Log.println(WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.setTxPower(WIFI_POWER_15dBm);  // Lower power, so the power bank voltage does not drop
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) delay(100);
  if (WiFi.status() == WL_CONNECTED) startWiFiServices();
  else Log.println("Wi-Fi is slow, still trying. USB commands work.");
}

// A held key keeps repeating. When it is released or the Wi-Fi drops, the car stops after MANUAL_MS.
void driveByHand(int left, int right) {
  manualLeft = left; manualRight = right;
  manualUntil = millis() + Tune::MANUAL_MS;
}

void readCommands() {
  static unsigned long lastMs = 0;
  if (millis() - lastMs < 20) return;
  lastMs = millis();

  char cmd = 0;
  if (!wifiReady && stopped && WiFi.status() == WL_CONNECTED) startWiFiServices();
  if (wifiReady) {
    if (stopped) ArduinoOTA.handle();  // New code is accepted only while the car is stopped
    if (logServer.hasClient()) {
      if (logClient) logClient.stop();
      logClient = logServer.accept();
      logClient.setNoDelay(true);
      Log.println("\n=== Connected: r = run, s = stop, arrow keys = drive by hand, l = way back left/across ===");
      Log.print("Last restart: "); Log.println(restartReason());
    }
    while (logClient && logClient.available()) { char c = logClient.read(); if (c > ' ') cmd = c; }
  }
  while (Serial.available()) { char c = Serial.read(); if (c > ' ') cmd = c; }

  // The BOOT button on the ESP32 starts and stops too, without laptop or Wi-Fi.
  static int pressedTicks = 0;
  pressedTicks = digitalRead(Pins::BOOT_BUTTON) == LOW ? pressedTicks + 1 : 0;
  if (pressedTicks == 3) cmd = stopped ? 'r' : 's';           // Held for 60 ms, counts once per press

  if (cmd == 's') { stopped = true; startRequested = false; manualUntil = 0; Log.println(">>> STOPPED"); }
  if (cmd == 'r') { stopped = true; startRequested = true; manualUntil = 0; }
  if (stopped && !startRequested) {
    if (cmd == 'l') {
      returnLeft = !returnLeft;
      Log.println(returnLeft ? ">>> With a puck: CURVE LEFT to the same line" : ">>> With a puck: STRAIGHT ACROSS to the other side");
    }
    if (cmd == 'f') driveByHand(Tune::DRIVE_PWM, Tune::DRIVE_PWM);
    if (cmd == 'b') driveByHand(-Tune::REVERSE_PWM, -Tune::REVERSE_PWM);
    if (cmd == 'a') driveByHand(-Tune::SPIN_PWM, Tune::SPIN_PWM);
    if (cmd == 'd') driveByHand(Tune::SPIN_PWM, -Tune::SPIN_PWM);
  }
}

void setup() {
  Serial.begin(115200);
  for (int pin : { Pins::ENA, Pins::IN1, Pins::IN2, Pins::IN3, Pins::IN4, Pins::ENB, Pins::STATUS_LED, Pins::TRIG_RIGHT }) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }
  setMotors(0, 0);
  for (int pin : { Pins::IR_LEFT, Pins::IR_CENTER, Pins::IR_RIGHT, Pins::ECHO_RIGHT }) pinMode(pin, INPUT);
  pinMode(Pins::BOOT_BUTTON, INPUT_PULLUP);
  startLineSampler();
  attachInterrupt(digitalPinToInterrupt(Pins::ECHO_RIGHT), onEcho, CHANGE);
  delay(300);

  Log.println("\n=== PUCK PATROL v2 ===");
  setupWiFi();
  Log.println(">>> Waiting: send 'r' to run");
}

void loop() {
  unsigned long tickStart = millis();
  readCommands();

  if (startRequested) {
    startRequested = false;
    setMotors(0, 0);
    Log.println(">>> Starting in 2 seconds...");
    delay(2000);
    stopped = false;
    startRun();
  }

  if (stopped) {
    if (millis() < manualUntil) {      // Soft start: change the power in small steps
      setMotors(leftPwm + constrain(manualLeft - leftPwm, -12, 12), rightPwm + constrain(manualRight - rightPwm, -12, 12));
    } else {
      if (leftPwm != 0 || rightPwm != 0) setMotors(0, 0);
      updateSonarParked();
    }
    if (state != State::DONE) digitalWrite(Pins::STATUS_LED, (millis() / 400) & 1);
  } else {
    missionTick();
  }
  logStatus();
  while (millis() - tickStart < Tune::LOOP_MS) {}
}
