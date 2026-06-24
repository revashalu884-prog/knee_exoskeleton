#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>

#define ENCODER_A 18
#define ENCODER_B 19
#define IN1 25
#define IN2 26
#define ENA 27
#define EMG_PIN 34

Adafruit_MPU6050 mpu;

// ─── Encoder ───────────────────────────────────────────────
volatile long encoderCount = 0;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

void IRAM_ATTR encoderISR() {
  portENTER_CRITICAL_ISR(&mux);
  encoderCount += (digitalRead(ENCODER_B) == HIGH) ? 1 : -1;
  portEXIT_CRITICAL_ISR(&mux);
}

// ─── PID ───────────────────────────────────────────────────
double Kp = 2.0, Ki = 0.0, Kd = 0.0;
double prevError = 0, integral = 0;
unsigned long lastPIDTime = 0;

int computePID(double current, double target) {
  unsigned long now = millis();
  double dt = max((now - lastPIDTime) / 1000.0, 0.01);
  lastPIDTime = now;
  double error = target - current;
  integral = constrain(integral + error * dt, -255.0 / max(Ki, 0.001), 255.0 / max(Ki, 0.001));
  double out = Kp * error + Ki * integral + Kd * (error - prevError) / dt;
  prevError = error;
  return (int)constrain(abs(out), 0, 255);
}

void resetPID() { integral = prevError = 0; lastPIDTime = millis(); }

// ─── Motor ─────────────────────────────────────────────────
void motorOff()            { ledcWrite(ENA, 0); digitalWrite(IN1, LOW);  digitalWrite(IN2, LOW);  }
void motorForward(int spd) { ledcWrite(ENA, constrain(spd, 0, 255)); digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);  }
void motorReverse(int spd) { ledcWrite(ENA, constrain(spd, 0, 255)); digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH); }

// ─── State ─────────────────────────────────────────────────
enum State { IDLE, MOVING_FORWARD, HOLDING, MOVING_REVERSE, MANUAL_REVERSE, COOLDOWN };
State currentState = IDLE;

// ─── Flags & Timers ────────────────────────────────────────
bool emgEnabled = true, baselineSet = false;
float baselineAccelX = 0;
unsigned long cooldownStart = 0, lastMPUPrint = 0, lastCountdown = 0;
const unsigned long COOLDOWN_DURATION = 5000;

// ─── Setup ─────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  if (!mpu.begin()) { Serial.println("MPU6050 not found!"); while (1); }
  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  pinMode(ENCODER_A, INPUT_PULLUP);
  pinMode(ENCODER_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCODER_A), encoderISR, RISING);

  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  ledcAttach(ENA, 1000, 8);
  motorOff();
  lastPIDTime = lastMPUPrint = millis();

  Serial.println("Ready. Commands: s=forward b=return r=manual-reverse x=stop e=toggle-EMG");
}

// ─── Loop ──────────────────────────────────────────────────
void loop() {
  // ── Commands ──
  if (Serial.available()) {
    char cmd = Serial.read();
    if      (cmd == 's' && currentState == IDLE) { currentState = MOVING_FORWARD; resetPID(); Serial.println("Moving to 2000..."); }
    else if (cmd == 'b') { currentState = MOVING_REVERSE;  baselineSet = false; resetPID(); Serial.println("Returning to 0..."); }
    else if (cmd == 'r') { currentState = MANUAL_REVERSE;  baselineSet = false; motorReverse(150); Serial.println("Manual reverse — press x to stop."); }
    else if (cmd == 'x') { currentState = IDLE;            baselineSet = false; motorOff(); Serial.println("Stopped."); }
    else if (cmd == 'e') { emgEnabled = !emgEnabled; Serial.println(emgEnabled ? "EMG ON" : "EMG OFF"); }
  }

  // ── Reads ──
  int emgValue = analogRead(EMG_PIN);
  long enc; portENTER_CRITICAL(&mux); enc = encoderCount; portEXIT_CRITICAL(&mux);
  sensors_event_t a, g, temp; mpu.getEvent(&a, &g, &temp);
  float accelX = a.acceleration.x;

  // ── Hard limit ──
  if (enc >= 2000 && currentState == MOVING_FORWARD) {
    motorOff(); resetPID();
    baselineAccelX = accelX; baselineSet = true;
    currentState = HOLDING;
    Serial.print("Held at 2000. Baseline accel X: "); Serial.println(baselineAccelX);
  }

  // ── MPU trigger ──
  if (currentState == HOLDING && baselineSet && abs(accelX - baselineAccelX) >= 1.0) {
    currentState = MOVING_REVERSE; baselineSet = false; resetPID();
    Serial.println("Accel X shift detected — reversing...");
  }

  // ── EMG trigger — fires on any reading above threshold, no duration needed ──
  if (emgEnabled && currentState == IDLE && emgValue > 2000) {
    currentState = MOVING_FORWARD; resetPID();
    Serial.println("EMG triggered — moving to 2000...");
  }

  // ── State machine ──
  int pidOut = 0;
  switch (currentState) {
    case IDLE:           motorOff(); break;
    case MOVING_FORWARD: (enc >= 2000) ? motorOff() : motorForward(pidOut = computePID(enc, 2000)); break;
    case HOLDING:        motorOff(); break;
    case MANUAL_REVERSE: motorReverse(150); break;

    case MOVING_REVERSE:
      if (abs(enc) <= 5) {
        motorOff(); resetPID(); baselineSet = false;
        cooldownStart = millis(); lastCountdown = millis();
        currentState = COOLDOWN;
        Serial.println("Returned to 0. 5s cooldown...");
      } else {
        motorReverse(pidOut = computePID(enc, 0));
      }
      break;

    case COOLDOWN:
      motorOff();
      if (millis() - lastCountdown >= 1000) {
        lastCountdown = millis();
        unsigned long remaining = (COOLDOWN_DURATION - (millis() - cooldownStart)) / 1000 + 1;
        Serial.print("Cooldown: "); Serial.print(remaining); Serial.println("s remaining...");
      }
      if (millis() - cooldownStart >= COOLDOWN_DURATION) {
        currentState = IDLE;
        Serial.println("Cooldown done. Ready.");
      }
      break;
  }

  // ── Serial output ──
  Serial.print("EMG:"); Serial.print(emgValue);
  Serial.print(" | Enc:"); Serial.print(enc);
  Serial.print(" | Err:"); Serial.print((int)((currentState == MOVING_REVERSE ? 0 : 2000) - enc));
  Serial.print(" | PID:"); Serial.print(pidOut);
  Serial.print(" | State:");
  const char* states[] = {"IDLE","FWD","HOLD","REV","MAN-REV","COOLDOWN"};
  Serial.print(states[currentState]);
  Serial.print(" | AccX:"); Serial.print(accelX);
  if (baselineSet) { Serial.print(" | Diff:"); Serial.print(abs(accelX - baselineAccelX)); }
  Serial.println();

  // ── MPU full print every 500ms ──
  if (millis() - lastMPUPrint >= 500) {
    lastMPUPrint = millis();
    Serial.print("Accel(m/s²) X:"); Serial.print(a.acceleration.x); Serial.print(" Y:"); Serial.print(a.acceleration.y); Serial.print(" Z:"); Serial.println(a.acceleration.z);
    Serial.print("Gyro(rad/s) X:"); Serial.print(g.gyro.x);         Serial.print(" Y:"); Serial.print(g.gyro.y);         Serial.print(" Z:"); Serial.println(g.gyro.z);
    Serial.print("Temp:"); Serial.print(temp.temperature); Serial.println("C");
    Serial.println("─────────────────────────────");
  }

  delay(500);
}