#include <Arduino.h>
#include <esp_arduino_version.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>

// BigBen coupled arm + pendulum logger
const int ARM_A = 26, ARM_B = 27;
const int PEND_A = 34, PEND_B = 35;
const int MOTOR_ENA = 23, MOTOR_IN1 = 33, MOTOR_IN2 = 25;

const int ARM_CPR = 1480;
const int PEND_CPR = 600 * 4;  // Working pendulum encoder: 2400 x4 counts/rev
const int ARM_SIGN = 1, PEND_SIGN = 1; // Working encoder direction; verify model axes.
const float SUPPLY_V = 12.0f;  // Nominal; update to actual supply setting.
const float MAX_V = 5.0f;     // Initial coupled-test voltage limit.
const int TRAVEL_COUNTS = ARM_CPR * 200 / 360;

const uint32_t SAMPLE_US = 5000;    // 200 Hz
const uint32_t BASELINE_US = 100000;
const uint32_t DRIVE_US = 400000;  // Short excitation for coupled motion
const uint32_t COAST_US = 3000000;  // Record pendulum oscillations after motor off
const uint32_t DRIVE_END = BASELINE_US + DRIVE_US;
const uint32_t END_US = DRIVE_END + COAST_US;
const size_t CAPACITY = END_US / SAMPLE_US + 1;

const int PWM_CHANNEL = 0;
bool pwmReady = false;
portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
volatile int32_t armCount = 0, pendCount = 0;
volatile uint8_t armState = 0, pendState = 0;
DRAM_ATTR static const int8_t steps[16] = {
  0, 1,-1, 0, -1,0,0,1, 1,0,0,-1, 0,-1,1,0
};
struct Sample {
  uint32_t t;
  int32_t arm, pend;
  float voltage;
};
Sample samples[CAPACITY];

void IRAM_ATTR armISR() {
  portENTER_CRITICAL_ISR(&lock);
  uint8_t s = (digitalRead(ARM_A)<<1) | digitalRead(ARM_B);
  armCount += ARM_SIGN * steps[(armState<<2)|s];
  armState = s;
  portEXIT_CRITICAL_ISR(&lock);
}
void IRAM_ATTR pendISR() {
  portENTER_CRITICAL_ISR(&lock);
  uint8_t s = (digitalRead(PEND_A)<<1) | digitalRead(PEND_B);
  pendCount += PEND_SIGN * steps[(pendState<<2)|s];
  pendState = s;
  portEXIT_CRITICAL_ISR(&lock);
}
void readCounts(int32_t &a, int32_t &p) {
  portENTER_CRITICAL(&lock);
  a = armCount;
  p = pendCount;
  portEXIT_CRITICAL(&lock);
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
}
void driveMotor(float voltage) {
  stopMotor();
  digitalWrite(MOTOR_IN1, voltage > 0 ? HIGH : LOW);
  digitalWrite(MOTOR_IN2, voltage < 0 ? HIGH : LOW);
  writePWM(constrain((int)lroundf(fabsf(voltage)*255.0f/SUPPLY_V),0,255));
}

void runExperiment(float voltage) {
  if (!pwmReady) { Serial.println("# PWM unavailable."); return; }
  stopMotor();
  Serial.println("# Start with pendulum hanging DOWN and both joints stationary.");
  Serial.println("# Recording; ! aborts immediately.");
  Serial.flush();
  int32_t a0, p0;
  readCounts(a0,p0);
  uint32_t start = micros(), next = 0;
  size_t n = 0;
  bool allowed = true, driving = false;
  const char* status = "complete";

  while (true) {
    uint32_t t = micros()-start;
    int32_t a,p;
    readCounts(a,p);
    a -= a0; p -= p0;

    // Bound serial work and keep a physical power disconnect available.
    for (int i=0; i<16 && Serial.available(); ++i) {
      if (Serial.read()=='!') {
        stopMotor();
        allowed=false; driving=false; status="aborted";
        break;
      }
    }
    if (!strcmp(status,"aborted")) break;
    if (allowed && llabs((long long)a)>=TRAVEL_COUNTS) {
      allowed=false; status="travel_limit";
    }
    bool target=allowed && t>=BASELINE_US && t<DRIVE_END;
    if (target!=driving) {
      if (target) driveMotor(voltage); else stopMotor();
      driving=target;
    }
    if (t>=next && n<CAPACITY) {
      samples[n++]={t,a,p,driving?voltage:0.0f};
      next=(t/SAMPLE_US+1)*SAMPLE_US;
    }
    if (t>=END_US) break;
    delay(1);
  }
  stopMotor();

  Serial.println("time,input,arm_position,arm_velocity,pendulum_position,pendulum_velocity");
  const double ka=2.0*PI/ARM_CPR, kp=2.0*PI/PEND_CPR;
  for(size_t i=0;i<n;++i) {
    const Sample &s=samples[i];
    double wa=0,wp=0;
    if(i>0) {
      double dt=(s.t-samples[i-1].t)*1e-6;
      wa=(s.arm-samples[i-1].arm)*ka/dt;
      wp=(s.pend-samples[i-1].pend)*kp/dt;
    }
    Serial.printf("%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n",
      s.t*1e-6,s.voltage,s.arm*ka,wa,s.pend*kp,wp);
  }
  Serial.printf("# End: %s, %u samples\n> ",status,(unsigned)n);
}

void setup() {
  pinMode(MOTOR_ENA,OUTPUT); digitalWrite(MOTOR_ENA,LOW);
  pinMode(MOTOR_IN1,OUTPUT); pinMode(MOTOR_IN2,OUTPUT);
  stopMotor();
  Serial.begin(115200);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  pwmReady=ledcAttach(MOTOR_ENA,1000,8);
#else
  pwmReady=ledcSetup(PWM_CHANNEL,1000,8)>0;
  if(pwmReady) ledcAttachPin(MOTOR_ENA,PWM_CHANNEL);
#endif
  stopMotor();
  pinMode(ARM_A,INPUT_PULLUP); pinMode(ARM_B,INPUT_PULLUP);
  // GPIO34/35 have no internal pullups. Use suitable external pullups
  // if the encoder outputs need them; signals must be 3.3 V compatible.
  pinMode(PEND_A,INPUT); pinMode(PEND_B,INPUT);
  armState=(digitalRead(ARM_A)<<1)|digitalRead(ARM_B);
  pendState=(digitalRead(PEND_A)<<1)|digitalRead(PEND_B);
  attachInterrupt(digitalPinToInterrupt(ARM_A),armISR,CHANGE);
  attachInterrupt(digitalPinToInterrupt(ARM_B),armISR,CHANGE);
  attachInterrupt(digitalPinToInterrupt(PEND_A),pendISR,CHANGE);
  attachInterrupt(digitalPinToInterrupt(PEND_B),pendISR,CHANGE);
  Serial.println("# Coupled logger. Enter signed volts; p reads counts; ! stops.");
  Serial.println("# 0.1 s baseline, 0.4 s drive, 3 s coast, 200 Hz.");
  Serial.print("> ");
}

void loop() {
  static char line[24];
  static size_t len=0;
  static bool overflow=false;
  for(int i=0;i<32 && Serial.available();++i) {
    char c=(char)Serial.read();
    if(c=='!') {
      stopMotor(); len=0; overflow=false;
    } else if(c=='\n' || c=='\r') {
      if(overflow) Serial.println("# Command too long.");
      else if(len) {
        line[len]='\0';
        if(!strcmp(line,"p")) {
          int32_t a,p; readCounts(a,p);
          Serial.printf("# Arm counts: %ld | Pendulum counts: %ld\n",(long)a,(long)p);
        } else {
          char* end;
          float v=strtof(line,&end);
          if(end==line || *end!='\0' || !isfinite(v) || fabsf(v)>MAX_V)
            Serial.println("# Enter a voltage between -5 and +5 V.");
          else if(v==0) stopMotor();
          else runExperiment(v);
        }
      }
      len=0; overflow=false;
    } else if(c=='\b' || c==127) {
      if(len) --len;
    } else if(len<sizeof(line)-1) line[len++]=c;
    else overflow=true;
  }
  delay(1);
}
