
```cpp
#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// =====================
// PCA9685 SERVO CONFIG
// =====================
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x41, Wire1);
const uint8_t SERVO_PIN = 0; 
const int SERVOMIN = 102;  // Min pulse (0 degrees)
const int SERVOMAX = 512;  // Max pulse (300 degrees - adjust if using 180° servo)
int currentServoAngle = -1; // State tracker to prevent I2C spam

// =====================
// NRF24 CONFIGURATION
// =====================
RF24 radio(8, 9);
const byte address[6] = {'H','E','R','0','E','S'};

struct __attribute__((packed)) WheelData {
  float w1;
  float w2;
  float w3;
  float w4;
  float w5; 
  int auxCommand; // Replaced enablePID. Use this to send button states (e.g. 1 or 0)
};
WheelData data;

// =====================
// TARGET & ACTUAL RPM
// =====================
float target1 = 0; float target2 = 0; float target3 = 0; float target4 = 0; float target5 = 0; 
float rpm1 = 0;    float rpm2 = 0;    float rpm3 = 0;    float rpm4 = 0;
int receivedCommand = 0; 
bool usePID = true; // Hardcoded to true now that the variable is used for commands

// =====================
// TARGET RAMPING TRACKERS
// =====================
float reqTarget1 = 0; float reqTarget2 = 0; float reqTarget3 = 0; float reqTarget4 = 0;

// =====================
// ENCODER TRACKERS
// =====================
struct __attribute__((packed)) EncoderData {
  long c1; long c2; long c3; long c4;
};
long lastC1 = 0; long lastC2 = 0; long lastC3 = 0; long lastC4 = 0;
volatile long rawC1 = 0; volatile long rawC2 = 0; volatile long rawC3 = 0; volatile long rawC4 = 0;

// =====================
// TIMEOUT & HARDWARE PINS
// =====================
unsigned long lastReceiveTime = 0;
const unsigned long timeout = 200;

#define M1_CW   20
#define M1_CCW  28
#define M2_CW   27
#define M2_CCW  21
#define M3_CW   16
#define M3_CCW  17
#define M4_CW   6
#define M4_CCW  18
#define M5_CW   19
#define M5_CCW  7

#define BUZZER_PIN 13
unsigned long buzzerEndTime = 0;

// =====================
// PID GAINS & TRACKERS
// =====================
struct PIDGains { float kp; float ki; float kd; float kf; };
PIDGains m2_gains = {0.45, 0.08, 0.0,  0.22};
PIDGains m4_gains = {0.45, 0.08, 0.0,  0.22};
PIDGains m1_gains = {0.38, 0.08, 0.02, 0.18}; 
PIDGains m3_gains = {0.38, 0.08, 0.02, 0.18};

float prevErr1 = 0; float prevErr2 = 0; float prevErr3 = 0; float prevErr4 = 0;
float integ1 = 0;   float integ2 = 0;   float integ3 = 0;   float integ4 = 0;

const int PID_INTERVAL = 20;
unsigned long lastPID = 0;

const float MOTOR_PPR = 7.0;
const float GEAR_RATIO = 19.2;
const float TICKS_PER_REV = (MOTOR_PPR * 4.0) * GEAR_RATIO;
const float wheelFactor = 60.0 / TICKS_PER_REV;

void setup() {
  delay(1000);
  Serial.begin(115200);

  // =====================
  // SERVO / I2C SETUP
  // =====================
  Wire1.setSDA(2);
  Wire1.setSCL(3);
  Wire1.begin();

  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(50);
  Serial.println("STATUS HARDWARE: PCA9685 READY");

  // Move to default starting angle
  setServoAngle(SERVO_PIN, 120);

  // =====================
  // PWM & SERIAL SETUP
  // =====================
  analogWriteRange(256);
  analogWriteFreq(20000);

  Serial2.setRX(5);
  Serial2.setTX(4);
  Serial2.begin(115200);
  Serial2.setTimeout(2);

  pinMode(M1_CW, OUTPUT);   pinMode(M1_CCW, OUTPUT);
  pinMode(M2_CW, OUTPUT);   pinMode(M2_CCW, OUTPUT);
  pinMode(M3_CW, OUTPUT);   pinMode(M3_CCW, OUTPUT);
  pinMode(M4_CW, OUTPUT);   pinMode(M4_CCW, OUTPUT);
  pinMode(M5_CW, OUTPUT);   pinMode(M5_CCW, OUTPUT);
  
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  triggerBuzzer(500);

  // =====================
  // NRF24 SETUP
  // =====================
  SPI1.setSCK(10);  SPI1.setTX(11);  SPI1.setRX(12);
  SPI1.begin();

  radio.begin(&SPI1);
  if (radio.isChipConnected()) {
    Serial.println("STATUS HARDWARE: RECEIVER NRF24 READY");
  } else {
    Serial.println("STATUS HARDWARE: RECEIVER NRF24 NOT FOUND!");
  }

  radio.setChannel(123);
  radio.setPALevel(RF24_PA_HIGH);
  radio.openReadingPipe(0, address);
  radio.enableDynamicPayloads();
  radio.setDataRate(RF24_250KBPS);
  radio.startListening();

  lastPID = millis();
}

void loop() {
  getNRFData();
  processRawEncoderBuffer();
  handleServoCommands();
  
  if (millis() - lastPID >= PID_INTERVAL) {
    lastPID = millis();
    
    rampTargets(); 
    calculateSynchronizedRPM();
    updateBuzzer();
    runPID();
    printData();
  }
}

// ==========================================
// SERVO LOGIC
// ==========================================
void handleServoCommands() {
  // Example: If transmitter sends '1' (Circle pressed), move to 200 degrees.
  // If transmitter sends '0' (Circle released), snap back to 120 degrees.
  
  int targetAngle;
  
  if (receivedCommand == 1) {
    targetAngle = 45; // Change this to your desired pressed angle
  } else {
    targetAngle = 205; // Default state
  }

  // Only send the I2C command if the angle has changed to avoid bus spam
  if (currentServoAngle != targetAngle) {
    setServoAngle(SERVO_PIN, targetAngle);
  }
}

void setServoAngle(uint8_t channel, int angle) {
  // Constrain to the max physical rotation of your servo
  angle = constrain(angle, 0, 300); 
  
  int pulseLength = map(angle, 0, 300, SERVOMIN, SERVOMAX);
  pwm.setPWM(channel, 0, pulseLength);
  
  currentServoAngle = angle;
}

// ==========================================
// TARGET RAMPING
// ==========================================
void rampTargets() {
  const float MAX_RPM_STEP = 20.0; 

  if (target1 < reqTarget1) target1 = min(target1 + MAX_RPM_STEP, reqTarget1);
  else if (target1 > reqTarget1) target1 = max(target1 - MAX_RPM_STEP, reqTarget1);

  if (target2 < reqTarget2) target2 = min(target2 + MAX_RPM_STEP, reqTarget2);
  else if (target2 > reqTarget2) target2 = max(target2 - MAX_RPM_STEP, reqTarget2);

  if (target3 < reqTarget3) target3 = min(target3 + MAX_RPM_STEP, reqTarget3);
  else if (target3 > reqTarget3) target3 = max(target3 - MAX_RPM_STEP, reqTarget3);

  if (target4 < reqTarget4) target4 = min(target4 + MAX_RPM_STEP, reqTarget4);
  else if (target4 > reqTarget4) target4 = max(target4 - MAX_RPM_STEP, reqTarget4);
}

// ==========================================
// NRF24 & SENSORS
// ==========================================
void getNRFData() {
  if (radio.available()) {
    radio.read(&data, sizeof(data));

    reqTarget1 = data.w1;
    reqTarget2 = data.w2;
    reqTarget3 = data.w3;
    reqTarget4 = data.w4;
    target5 = data.w5; 
    receivedCommand = data.auxCommand; // Read the command integer

    lastReceiveTime = millis();
  }

  if (millis() - lastReceiveTime > timeout) {
    reqTarget1 = reqTarget2 = reqTarget3 = reqTarget4 = target5 = 0; 
    integ1 = integ2 = integ3 = integ4 = 0;
    prevErr1 = prevErr2 = prevErr3 = prevErr4 = 0;
    // Optional: add failsafe for servo here if signal is lost
  }
}

void processRawEncoderBuffer() {
  if (Serial2.available() >= sizeof(EncoderData)) {
    EncoderData enc;
    Serial2.readBytes((byte*)&enc, sizeof(EncoderData));
    rawC1 = enc.c1; rawC2 = enc.c2; rawC3 = enc.c3; rawC4 = enc.c4;
    while (Serial2.available() > 0) { Serial2.read(); }
  }
}

void calculateSynchronizedRPM() {
  const float dt = 0.020;
  long d1 = rawC1 - lastC1; long d2 = rawC2 - lastC2; long d3 = rawC3 - lastC3; long d4 = rawC4 - lastC4;
  lastC1 = rawC1; lastC2 = rawC2; lastC3 = rawC3; lastC4 = rawC4;

  float raw_rpm1 = ((float)d1 / dt) * wheelFactor;
  float raw_rpm2 = ((float)d2 / dt) * wheelFactor;
  float raw_rpm3 = ((float)d3 / dt) * wheelFactor;
  float raw_rpm4 = ((float)d4 / dt) * wheelFactor;

  rpm1 = (0.3 * raw_rpm1) + (0.7 * rpm1);
  rpm2 = (0.3 * raw_rpm2) + (0.7 * rpm2);
  rpm3 = (0.3 * raw_rpm3) + (0.7 * rpm3);
  rpm4 = (0.3 * raw_rpm4) + (0.7 * rpm4);
}

// ==========================================
// PID & MOTOR CONTROL
// ==========================================
float computePID(float target, float actual, float &prevErr, float &integ, PIDGains gains) {
  float dt = 0.020;
  float err = target - actual;
  integ += err * dt;

  if (gains.ki != 0) {
    float maxInteg = 425.0 / gains.ki;
    integ = constrain(integ, -maxInteg, maxInteg);
  }

  float deriv = (err - prevErr) / dt;
  float output = (gains.kf * target) + (gains.kp * err) + (gains.ki * integ) + (gains.kd * deriv);
  prevErr = err;
  return constrain(output, -425, 425);
}

void motorWrite(float pwm, int pinCW, int pinCCW) {
  int val = constrain(abs(pwm), 0, 255);
  const int MIN_PWM = 55;

  if (val > 0 && val < MIN_PWM) {
    val = MIN_PWM;
  }

  if (pwm > 2) {
    analogWrite(pinCW, val);
    analogWrite(pinCCW, 0);
  }
  else if (pwm < -2) {
    analogWrite(pinCW, 0);
    analogWrite(pinCCW, val);
  }
  else {
    analogWrite(pinCW, 0);
    analogWrite(pinCCW, 0);
  }
}

void runPID() {
  const float RPM_DEADZONE = 8.0;

  if (abs(target1) < RPM_DEADZONE) { target1 = 0; integ1 = 0; prevErr1 = 0; }
  if (abs(target2) < RPM_DEADZONE) { target2 = 0; integ2 = 0; prevErr2 = 0; }
  if (abs(target3) < RPM_DEADZONE) { target3 = 0; integ3 = 0; prevErr3 = 0; }
  if (abs(target4) < RPM_DEADZONE) { target4 = 0; integ4 = 0; prevErr4 = 0; }

  float pwm1, pwm2, pwm3, pwm4, pwm5;

  if (usePID) {
    pwm1 = computePID(target1, rpm1, prevErr1, integ1, m1_gains);
    pwm2 = computePID(target2, rpm2, prevErr2, integ2, m2_gains);
    pwm3 = computePID(target3, rpm3, prevErr3, integ3, m3_gains);
    pwm4 = computePID(target4, rpm4, prevErr4, integ4, m4_gains);
  } else {
    const float rpmToPwm = 255.0 / 425.0; 
    pwm1 = target1 * rpmToPwm;
    pwm2 = target2 * rpmToPwm;
    pwm3 = target3 * rpmToPwm;
    pwm4 = target4 * rpmToPwm;
  }

  const float rpmToPwm = 255.0 / 425.0;
  pwm5 = target5 * rpmToPwm;

  if (target1 == 0) pwm1 = 0;
  if (target2 == 0) pwm2 = 0;
  if (target3 == 0) pwm3 = 0;
  if (target4 == 0) pwm4 = 0;
  if (target5 == 0) pwm5 = 0;

  motorWrite(pwm1, M1_CW, M1_CCW);
  motorWrite(pwm2, M2_CW, M2_CCW);
  motorWrite(pwm3, M3_CW, M3_CCW);
  motorWrite(pwm4, M4_CW, M4_CCW);
  motorWrite(pwm5, M5_CW, M5_CCW);
}

// ==========================================
// UTILITIES
// ==========================================
void printData() {
  if (millis() - lastReceiveTime <= timeout) {
    Serial.print("[OK] ");
  } else {
    Serial.print("[!!] ");
  }

  Serial.printf(
    "Cmd:%d | Srv:%d° | T5:%.1f | T:%.1f,%.1f,%.1f,%.1f\n",
    receivedCommand, currentServoAngle, target5, 
    target1, target2, target3, target4
  );
}

void triggerBuzzer(int durationMs) {
  digitalWrite(BUZZER_PIN, HIGH);
  buzzerEndTime = millis() + durationMs;
}

void updateBuzzer() {
  if (millis() > buzzerEndTime) { digitalWrite(BUZZER_PIN, LOW); }
}
```
