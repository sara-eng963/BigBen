// BigBen hardware I/O firmware v1 (ESP32). Controller runs on the PC.
// Commands (text lines): U<volts>  set voltage (also feeds the watchdog)
//                        E1 / E0   enable / disable motor
//                        Z         zero both counters (only while disabled)
//                        R         clear a latched fault (only while disabled)
//                        !         emergency stop (single character, immediate)
// Telemetry 100 Hz: T,seq,t_us,armCounts,pendCounts,appliedV,enabled,fault,invArm,invPend
// Faults: 1 watchdog, 2 arm limit, 3 stop command.
#include <Arduino.h>
#include <esp_arduino_version.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>

// ---- Pins (same as the working logger) ----
const int ARM_A = 26, ARM_B = 27;
const int PEND_A = 34, PEND_B = 35;
const int MOTOR_ENA = 23, MOTOR_IN1 = 33, MOTOR_IN2 = 25;

// ---- Settings ----
const uint32_t BAUD = 460800;
const uint32_t SAMPLE_US = 10000;        // 100 Hz
const uint32_t WATCHDOG_US = 50000;     // 50 ms without 'U' -> motor off
const float SUPPLY_V = 12.0f;           // 100 % duty = this voltage (measure it)
const float MAX_V = 12.0f;              // = supply; the PC-side model sets the real cap per run
const int ARM_CPR = 1500;               // new motor (was 1480)
const float ARM_LIMIT_DEG = 200.0f;     // each side of the zero; hard backstop above the PC-side 180 deg soft limit
const int32_t ARM_LIMIT_COUNTS = (int32_t)(ARM_CPR * ARM_LIMIT_DEG / 360.0f);
const int ARM_SIGN = 1, PEND_SIGN = 1;  // same as the logger

const int PWM_CHANNEL = 0;
bool pwmReady = false;
portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
volatile int32_t armCount = 0, pendCount = 0;
volatile uint8_t armState = 0, pendState = 0;
volatile uint32_t armInvalid = 0, pendInvalid = 0;
DRAM_ATTR static const int8_t steps[16] = {
  0, 1,-1, 0, -1,0,0,1, 1,0,0,-1, 0,-1,1,0
};

bool enabled = false;
uint8_t fault = 0;
float cmdV = 0, appliedV = 0;
uint32_t lastCmdUs = 0, seq = 0, nextTick = 0;

void IRAM_ATTR armISR() {
  portENTER_CRITICAL_ISR(&lock);
  uint8_t s = (digitalRead(ARM_A)<<1) | digitalRead(ARM_B);
  if ((armState ^ s) == 3) ++armInvalid;
  armCount += ARM_SIGN * steps[(armState<<2)|s];
  armState = s;
  portEXIT_CRITICAL_ISR(&lock);
}
void IRAM_ATTR pendISR() {
  portENTER_CRITICAL_ISR(&lock);
  uint8_t s = (digitalRead(PEND_A)<<1) | digitalRead(PEND_B);
  if ((pendState ^ s) == 3) ++pendInvalid;
  pendCount += PEND_SIGN * steps[(pendState<<2)|s];
  pendState = s;
  portEXIT_CRITICAL_ISR(&lock);
}
void readCounts(int32_t &a, int32_t &p) {
  portENTER_CRITICAL(&lock); a = armCount; p = pendCount; portEXIT_CRITICAL(&lock);
}
void readInvalid(uint32_t &a, uint32_t &p) {
  portENTER_CRITICAL(&lock); a = armInvalid; p = pendInvalid; portEXIT_CRITICAL(&lock);
}

void writePWM(int duty) {
  if (!pwmReady) return;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(MOTOR_ENA, duty);
#else
  ledcWrite(PWM_CHANNEL, duty);
#endif
}
void stopMotor() {
  writePWM(0);
  digitalWrite(MOTOR_IN1, LOW);
  digitalWrite(MOTOR_IN2, LOW);
  appliedV = 0;
}
void driveMotor(float v) {
  if (!isfinite(v)) { stopMotor(); return; }
  if (v > MAX_V) v = MAX_V;
  if (v < -MAX_V) v = -MAX_V;
  int duty = constrain((int)lroundf(fabsf(v) * 255.0f / SUPPLY_V), 0, 255);
  if (duty == 0) { stopMotor(); return; }
  if (v > 0) { digitalWrite(MOTOR_IN2, LOW);  digitalWrite(MOTOR_IN1, HIGH); }
  else       { digitalWrite(MOTOR_IN1, LOW);  digitalWrite(MOTOR_IN2, HIGH); }
  writePWM(duty);
  appliedV = (v > 0 ? 1.0f : -1.0f) * duty * SUPPLY_V / 255.0f;
}
void tripFault(uint8_t code) {
  enabled = false; cmdV = 0; stopMotor();
  fault = code;
  Serial.printf("# FAULT %u\n", (unsigned)code);
}

void handleLine(char* s) {
  switch (s[0]) {
    case 'U': {
      char* end; float v = strtof(s + 1, &end);
      if (end == s + 1 || *end != '\0' || !isfinite(v)) { Serial.println("# REJECT U"); return; }
      lastCmdUs = micros(); cmdV = v;
      if (enabled) driveMotor(v);
      break;
    }
    case 'E':
      if (s[1] == '1' && s[2] == '\0') {
        int32_t a, p; readCounts(a, p);
        if (fault) Serial.println("# REJECT E1: fault latched, send R");
        else if (labs((long)a) >= ARM_LIMIT_COUNTS) Serial.println("# REJECT E1: arm outside limit");
        else { cmdV = 0; lastCmdUs = micros(); enabled = true; }
      } else if (s[1] == '0' && s[2] == '\0') {
        enabled = false; cmdV = 0; stopMotor();
      } else Serial.println("# REJECT E");
      break;
    case 'Z':
      if (enabled) { Serial.println("# REJECT Z: disable first"); break; }
      portENTER_CRITICAL(&lock);
      armCount = 0; pendCount = 0; armInvalid = 0; pendInvalid = 0;
      portEXIT_CRITICAL(&lock);
      break;
    case 'R':
      if (enabled) Serial.println("# REJECT R: disable first");
      else fault = 0;
      break;
    default:
      Serial.println("# REJECT unknown");
  }
}

void readSerial() {
  static char line[24];
  static size_t len = 0;
  static bool overflow = false;
  for (int i = 0; i < 64 && Serial.available(); ++i) {
    char c = (char)Serial.read();
    if (c == '!') {                       // immediate stop, never waits for a newline
      stopMotor();
      if (!fault) tripFault(3);
      len = 0; overflow = false;
    } else if (c == '\n' || c == '\r') {
      if (overflow) Serial.println("# REJECT too long");
      else if (len) { line[len] = '\0'; handleLine(line); }
      len = 0; overflow = false;
    } else if (len < sizeof(line) - 1) line[len++] = c;
    else overflow = true;
  }
}

void sendTelemetry() {
  int32_t a, p; uint32_t ia, ip;
  readCounts(a, p); readInvalid(ia, ip);
  char buf[112];
  int n = snprintf(buf, sizeof(buf), "T,%lu,%lu,%ld,%ld,%.2f,%d,%u,%lu,%lu\n",
                   (unsigned long)seq++, (unsigned long)micros(), (long)a, (long)p,
                   appliedV, enabled ? 1 : 0, (unsigned)fault,
                   (unsigned long)ia, (unsigned long)ip);
  if (n > 0) Serial.write((const uint8_t*)buf, (size_t)n);
}

void setup() {
  pinMode(MOTOR_ENA, OUTPUT); digitalWrite(MOTOR_ENA, LOW);
  pinMode(MOTOR_IN1, OUTPUT); digitalWrite(MOTOR_IN1, LOW);
  pinMode(MOTOR_IN2, OUTPUT); digitalWrite(MOTOR_IN2, LOW);
  Serial.setRxBufferSize(1024);
  Serial.begin(BAUD);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  pwmReady = ledcAttach(MOTOR_ENA, 1000, 8);
#else
  pwmReady = ledcSetup(PWM_CHANNEL, 1000, 8) > 0;
  if (pwmReady) ledcAttachPin(MOTOR_ENA, PWM_CHANNEL);
#endif
  stopMotor();
  pinMode(ARM_A, INPUT_PULLUP); pinMode(ARM_B, INPUT_PULLUP);
  // GPIO34/35 have no internal pull-ups (same wiring as the working logger).
  pinMode(PEND_A, INPUT); pinMode(PEND_B, INPUT);
  armState  = (digitalRead(ARM_A)  << 1) | digitalRead(ARM_B);
  pendState = (digitalRead(PEND_A) << 1) | digitalRead(PEND_B);
  attachInterrupt(digitalPinToInterrupt(ARM_A),  armISR,  CHANGE);
  attachInterrupt(digitalPinToInterrupt(ARM_B),  armISR,  CHANGE);
  attachInterrupt(digitalPinToInterrupt(PEND_A), pendISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PEND_B), pendISR, CHANGE);
  Serial.printf("# BigBen HW I/O v1. Motor disabled. MAX_V=%.1f arm limit=%.0f deg\n",
                MAX_V, ARM_LIMIT_DEG);
  nextTick = micros() + SAMPLE_US;
}

void loop() {
  readSerial();
  uint32_t now = micros();
  if (enabled) {
    int32_t a, p; readCounts(a, p);
    if (labs((long)a) >= ARM_LIMIT_COUNTS) tripFault(2);
    else if ((uint32_t)(now - lastCmdUs) > WATCHDOG_US) tripFault(1);
  }
  if ((int32_t)(now - nextTick) >= 0) {
    nextTick += SAMPLE_US;
    if ((int32_t)(now - nextTick) >= 0) nextTick = now + SAMPLE_US;  // resync if late
    sendTelemetry();
  }
  yield();
}