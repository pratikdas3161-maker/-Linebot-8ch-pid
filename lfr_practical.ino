

#include <EEPROM.h>

// ===================== PINS =====================
const uint8_t AIN1 = 4, AIN2 = 3, PWMA = 9;
const uint8_t BIN1 = 6, BIN2 = 7, PWMB = 10;
const uint8_t STBY = 5;
const uint8_t BTN_CAL = 11, BTN_RUN = 12, LED = 13;

// ===================== CONFIG =====================
#define DEBUG_SENSORS 1       

const uint8_t NUM_SENSORS = 8;

// true  : line gives HIGHER analog reading than the floor (as in the demo code)
// false : line gives LOWER analog reading than the floor
// Verify with DEBUG_SENSORS: put a sensor over the line and see which way it moves.
const bool LINE_READS_HIGH = true;

// Motor wiring:
//  Sensor 0 (A0) side  -> Motor B
//  Sensor 7 (A7) side  -> Motor A
// (this matches the demo code's sign convention).
// If a motor spins the wrong way, flip its invert flag.
// If the robot turns AWAY from the line, your sensors are mirrored vs the motors:
// swap the two sides by setting SENSORS_REVERSED = true.
const bool MOTOR_A_INVERT  = false;
const bool MOTOR_B_INVERT  = false;
const bool SENSORS_REVERSED = false;

// Speeds (0-255)
const int BASE_SPEED   = 90;   // start low! raise only after PID is stable
const int START_SPEED  = 40;   // ramp starts here
const float RAMP_STEP  = 0.25; // speed added per loop tick (~0.5 s ramp)
const int MAX_REVERSE  = 70;   // inner wheel may reverse this much in sharp turns
const int CAL_SPEED    = 70;   // spin speed during calibration
const int SEARCH_SPEED = 90;   // spin speed when line is lost

// PID (STARTING POINTS ONLY - NOT TUNED FOR YOUR ROBOT)
// position error range is -3500..+3500
float Kp = 0.03;
float Ki = 0.0;
float Kd = 0.25;
const float INTEGRAL_MAX = 20000;   // anti-windup clamp on the integral sum

// Timing
const unsigned long LOOP_US = 2000;          // fixed PID period (2 ms)
const unsigned long LOST_TIMEOUT_MS = 1500;  // stop if line lost this long

// Sensor processing
const int NOISE_FLOOR  = 150;   // normalised values below this are ignored (0-1000)
const long LOST_TOTAL  = 300;   // sum of values below this = no line seen
const int MIN_RANGE    = 80;    // min (max-min) raw range for a sensor to be "valid"
const int EDGE_ERROR   = 1500;  // last position beyond this = line left via that side

// ===================== GLOBALS =====================
int16_t minV[NUM_SENSORS], maxV[NUM_SENSORS];
int     sensorValue[NUM_SENSORS];
bool    calibrated = false;

struct CalData {
  uint16_t magic;
  int16_t  minV[NUM_SENSORS];
  int16_t  maxV[NUM_SENSORS];
};
const uint16_t CAL_MAGIC = 0xA55A;

// ===================== MOTORS =====================
void driveMotor(uint8_t in1, uint8_t in2, uint8_t pwm, int speed, bool invert) {
  if (invert) speed = -speed;
  speed = constrain(speed, -255, 255);

  if (speed > 0) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
    analogWrite(pwm, speed);
  } else if (speed < 0) {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
    analogWrite(pwm, -speed);
  } else {
    digitalWrite(in1, HIGH);   // short brake
    digitalWrite(in2, HIGH);
    analogWrite(pwm, 0);
  }
}

void motorA(int s) { driveMotor(AIN1, AIN2, PWMA, s, MOTOR_A_INVERT); }
void motorB(int s) { driveMotor(BIN1, BIN2, PWMB, s, MOTOR_B_INVERT); }

void stopMotors() { motorA(0); motorB(0); }

// ===================== SENSORS =====================
int normalize(uint8_t i, int raw) {
  int range = maxV[i] - minV[i];
  if (range < MIN_RANGE) return 0;               // dead / uncalibrated sensor
  long v = (long)(raw - minV[i]) * 1000L / range;
  v = constrain(v, 0, 1000);
  if (!LINE_READS_HIGH) v = 1000 - v;
  return (int)v;
}

// Returns true if line is seen. position: +3500 (sensor 0 side) .. -3500 (sensor 7 side)
bool readLine(int &position) {
  long weighted = 0, total = 0;

  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    int v = normalize(i, analogRead(i));
    if (v < NOISE_FLOOR) v = 0;
    sensorValue[i] = v;

    uint8_t idx = SENSORS_REVERSED ? (NUM_SENSORS - 1 - i) : i;
    weighted += (long)v * ((long)idx * 1000L);
    total    += v;
  }

  if (total < LOST_TOTAL) return false;

  position = 3500 - (int)(weighted / total);
  return true;
}

// ===================== CALIBRATION =====================
void sampleCal() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    int v = analogRead(i);
    if (v < minV[i]) minV[i] = v;
    if (v > maxV[i]) maxV[i] = v;
  }
}

void sweep(int dir, unsigned long ms) {
  motorA(dir * CAL_SPEED);
  motorB(-dir * CAL_SPEED);
  unsigned long t = millis();
  while (millis() - t < ms) sampleCal();
}

void blinkLED(uint8_t n, int ms) {
  for (uint8_t i = 0; i < n; i++) {
    digitalWrite(LED, HIGH); delay(ms);
    digitalWrite(LED, LOW);  delay(ms);
  }
}

bool rangesValid() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++)
    if (maxV[i] - minV[i] < MIN_RANGE) return false;
  return true;
}

void calibrate() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { minV[i] = 1023; maxV[i] = 0; }

  digitalWrite(LED, HIGH);
  delay(500);

  // Robot must sweep fully across the line on both sides.
  // Tune these durations to your robot (wheel base / motor speed).
  sweep(+1, 600);
  sweep(-1, 1200);
  sweep(+1, 600);
  stopMotors();
  digitalWrite(LED, LOW);

  calibrated = rangesValid();

  if (calibrated) {
    CalData d;
    d.magic = CAL_MAGIC;
    for (uint8_t i = 0; i < NUM_SENSORS; i++) { d.minV[i] = minV[i]; d.maxV[i] = maxV[i]; }
    EEPROM.put(0, d);
    blinkLED(2, 150);
  } else {
    blinkLED(8, 60);   // fast blink = calibration failed (a sensor saw no contrast)
  }

#if DEBUG_SENSORS
  Serial.println(F("--- Calibration result (min max) ---"));
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    Serial.print(i); Serial.print(": ");
    Serial.print(minV[i]); Serial.print(' '); Serial.println(maxV[i]);
  }
  Serial.println(calibrated ? F("OK") : F("FAILED - check sensor height/line contrast"));
#endif
}

void loadCalibration() {
  CalData d;
  EEPROM.get(0, d);
  if (d.magic != CAL_MAGIC) return;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { minV[i] = d.minV[i]; maxV[i] = d.maxV[i]; }
  calibrated = rangesValid();
}

// ===================== BUTTONS =====================
bool pressed(uint8_t pin) {
  if (digitalRead(pin) != LOW) return false;
  delay(30);
  if (digitalRead(pin) != LOW) return false;
  while (digitalRead(pin) == LOW) {}
  delay(30);
  return true;
}

// ===================== RUN =====================
void runLoop() {
  float curSpeed = START_SPEED;
  float integral = 0;
  int   error = 0, prevError = 0, lastPos = 0;
  unsigned long lostSince = 0;

  unsigned long next = micros();
  digitalWrite(LED, HIGH);

  while (true) {
    if (digitalRead(BTN_RUN) == LOW) break;       // stop button

    // fixed-rate loop so the D term means the same thing every tick
    while ((long)(micros() - next) < 0) {}
    next += LOOP_US;
    if ((long)(micros() - next) > (long)(LOOP_US * 5)) next = micros();  // overrun guard

    if (curSpeed < BASE_SPEED) curSpeed += RAMP_STEP;

    int pos;
    if (readLine(pos)) {
      lostSince = 0;
      error = pos;
      lastPos = pos;

      integral += error;
      integral = constrain(integral, -INTEGRAL_MAX, INTEGRAL_MAX);

      float derivative = error - prevError;
      prevError = error;

      float corr = Kp * error + Ki * integral + Kd * derivative;

      // positive error = line toward sensor 0 = Motor B side -> slow B, speed up A
      int a = (int)(curSpeed + corr);
      int b = (int)(curSpeed - corr);
      motorA(constrain(a, -MAX_REVERSE, 255));
      motorB(constrain(b, -MAX_REVERSE, 255));

    } else {
      integral = 0;
      prevError = 0;
      if (lostSince == 0) lostSince = millis();

      if (millis() - lostSince > LOST_TIMEOUT_MS) break;   // truly lost: stop

      if (lastPos > EDGE_ERROR) {            // line left off the sensor-0 side
        motorA(SEARCH_SPEED);
        motorB(-SEARCH_SPEED);
      } else if (lastPos < -EDGE_ERROR) {    // line left off the sensor-7 side
        motorA(-SEARCH_SPEED);
        motorB(SEARCH_SPEED);
      } else {                               // gap in the line: keep going straight
        motorA((int)curSpeed);
        motorB((int)curSpeed);
      }
    }
  }

  stopMotors();
  digitalWrite(LED, LOW);
  while (digitalRead(BTN_RUN) == LOW) {}   // wait for release
  delay(50);
}

// ===================== SETUP / LOOP =====================
void setup() {
  // ADC prescaler 32 (~500 kHz ADC clock): faster than default, still accurate.
  ADCSRA = (ADCSRA & 0xF8) | 0x05;

  Serial.begin(115200);

  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT); pinMode(PWMA, OUTPUT);
  pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT); pinMode(PWMB, OUTPUT);
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);

  pinMode(BTN_CAL, INPUT_PULLUP);
  pinMode(BTN_RUN, INPUT_PULLUP);
  pinMode(LED, OUTPUT);

  stopMotors();
  loadCalibration();
  blinkLED(calibrated ? 1 : 3, 120);   // 1 blink = saved calibration loaded, 3 = need to calibrate
}

void loop() {
#if DEBUG_SENSORS
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint > 200) {
    lastPrint = millis();
    Serial.print(F("raw: "));
    for (uint8_t i = 0; i < NUM_SENSORS; i++) { Serial.print(analogRead(i)); Serial.print(' '); }
    int pos;
    bool on = readLine(pos);
    Serial.print(F("| pos: "));
    if (on) Serial.println(pos); else Serial.println(F("LOST"));
  }
#endif

  if (pressed(BTN_CAL)) {
    calibrate();
  } else if (pressed(BTN_RUN)) {
    if (!calibrated) {
      blinkLED(5, 80);        // not calibrated
    } else {
      delay(1000);            // hands off
      runLoop();
    }
  }
}
