#include <SPI.h>

#include <nRF24L01.h>
#include <RF24.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <FastLED.h>

// =====================
// FASTLED CONFIG
// =====================
#define LED_PIN     15
#define NUM_LEDS    63
#define BRIGHTNESS  100
#define LED_TYPE    WS2812B
#define COLOR_ORDER GRB
CRGB leds[NUM_LEDS];
unsigned long lastLedUpdate = 0;
const int LED_INTERVAL = 20;

// =====================
// PCA9685 CONFIG
// =====================
Adafruit_PWMServoDriver pca41 = Adafruit_PWMServoDriver(0x41, Wire1);
Adafruit_PWMServoDriver pca40 = Adafruit_PWMServoDriver(0x40, Wire1);

// =====================
// SMOOTH SERVO CONFIGURATION
// =====================
#define SERVO_CHANNEL    1
int servoCurrentPulse    = 3500; 
int servoTargetPulse     = 3500; 
const int SERVO_STEP_MS  = 1;    
int targetAngle          = 180;  

const int PULSE_MIN      = 500;  
const int PULSE_MAX      = 3500; 

// =====================
// NRF24 CONFIGURATION
// =====================
RF24 radio(8, 9);
const byte address[6] = {'H','E','R','0','E','S'};

struct __attribute__((packed)) WheelData {
  float w1;           // 4 bytes
  float w2;           // 4 bytes
  float w3;           // 4 bytes
  float w4;           // 4 bytes
  int8_t pwm5;        // 1 bytes
  int8_t pwm6;        // 1 bytes
  int8_t pwm7;        // 1 bytes
  int8_t pwm8;        // 1 bytes 
  int8_t pwm9;        // 1 bytes
  int8_t servoCommand;// 1 bytes 
  int8_t auxCommand;  // 1 bytes 
  // Total Payload Size: 23 bytes (Safely under 32-byte max)
};
WheelData data;

// =====================
// TARGET & ACTUAL RPM (M1-M4)
// =====================
float target1 = 0, target2 = 0, target3 = 0, target4 = 0;
float rpm1    = 0, rpm2    = 0, rpm3    = 0, rpm4    = 0;

int  receivedCommand = 10;
bool usePID          = true;

float reqTarget1 = 0, reqTarget2 = 0, reqTarget3 = 0, reqTarget4 = 0;

// =====================
// ENCODER TRACKERS
// =====================
struct __attribute__((packed)) EncoderData {
  int32_t c1; int32_t c2; int32_t c3; int32_t c4; int32_t c5; int32_t c6;  int32_t c7;
};

long lastC1 = 0, lastC2 = 0, lastC3 = 0, lastC4 = 0;
volatile long rawC1 = 0, rawC2 = 0, rawC3 = 0, rawC4 = 0; 
volatile long rawC7 = 0, rawC5 = 0, rawC6 = 0;   

// =====================
// TIMEOUT & HARDWARE PINS
// =====================
unsigned long lastReceiveTime = 0;
const unsigned long timeout   = 200;

// --- Mecannum wheels ---
#define M1_CW  5
#define M1_CCW 8
#define M2_CW   7
#define M2_CCW  6
#define M3_CW  12
#define M3_CCW 13
#define M4_CW   10
#define M4_CCW  15

// --- Arm motors (M5 & M6 via PCA40/41, M7-M9 via Native Pi Pico GPIO) ---
#define M5_CW  14   
#define M5_CCW 11
#define M6_CW  9   
#define M6_CCW  4

#define M7_CW    16
#define M7_CCW   17
#define M8_CW    19
#define M8_CCW   7
#define M9_CW    6
#define M9_CCW   18

#define BUZZER_PIN 13
unsigned long buzzerEndTime = 0;

// =====================
// PID GAINS — M1-M4 (mecannum)
// =====================
struct PIDGains { float kp; float ki; float kd; float kf; };
PIDGains m1_gains = {0.40, 0.05, 0.01, 0.30};
PIDGains m2_gains = {0.40, 0.05, 0.01, 0.30};
PIDGains m3_gains = {0.40, 0.05, 0.01, 0.30};
PIDGains m4_gains = {0.40, 0.05, 0.01, 0.30};

float prevErr1 = 0, prevErr2 = 0, prevErr3 = 0, prevErr4 = 0;
float integ1   = 0, integ2   = 0, integ3   = 0, integ4   = 0;

const int   PID_INTERVAL  = 20;
unsigned long lastPID     = 0;

const float MOTOR_PPR      = 7.0;
const float GEAR_RATIO     = 19.2;
const float TICKS_PER_REV  = (MOTOR_PPR * 4.0) * GEAR_RATIO;
const float wheelFactor    = 60.0 / TICKS_PER_REV;
const float RPM_TO_PWM     = 4096.0 / 425.0;

// --- GLOBAL VARIABLES FOR TIME-BASED M7 CONTROL ---
unsigned long m7_cw_duration  = 5931; 
unsigned long m7_ccw_duration = 4012; 
int           activeBoxHeight = 20;

// ARM SEQUENCE STATE MACHINE
enum ArmState {
  ARM_IDLE,
  STATE_S1_START,
  STATE_S1_M7_PICK,        
  STATE_S1_M8_TUTUP,
  STATE_S1_M9_NAIK,
  STATE_S1_M7_BELAKANG,

  STATE_S0_START,
  STATE_S0_M7_DROP,
  STATE_S0_M8_BUKA
};

ArmState     activeArmState  = ARM_IDLE;
unsigned long armStateTimer  = 0;
unsigned long armDelayTimer  = 0;
bool          isArmDelayPhase = false;
const unsigned long ARM_POST_MOVE_DELAY = 100;

// =====================
// MANUAL ARM STATE TRACKERS
// =====================
int lastM8Command = -1;
unsigned long m8MoveTimer = 0;
bool isM8Moving = false;
  static unsigned long lastManualTick = 0;

// =====================
// FUNCTION PROTOTYPES
// =====================
void setServoDegree(int degrees);
void moveServoSmooth(uint8_t channel, int &currentPulse, int targetPulse, unsigned long stepDelayMs);
void handleServoCommands();
void handleManualArmCommands();
void rampTargets();
void getNRFData();
void processRawEncoderBuffer();
void calculateSynchronizedRPM();
void runPID();
void motorWrite(float pwm, int pinCW, int pinCCW);
float computePID(float target, float actual, float &prevErr, float &integ, PIDGains gains);
void printData();
void triggerBuzzer(int durationMs);
void updateBuzzer();
void updateLEDs();
void updateArmSequenceStateMachine();
void armMotorCW(uint8_t pinCW, uint8_t pinCCW, int speed = 3482);
void armMotorCCW(uint8_t pinCW, uint8_t pinCCW, int speed = 3482);
void armMotorStop(uint8_t pinCW, uint8_t pinCCW);
void motorPinSetup(uint8_t pin) { pinMode(pin, OUTPUT); }

// =====================
// SETUP
// =====================
void setup() {
  delay(1000);
  Serial.begin(115200);

  FastLED.addLeds<LED_TYPE, LED_PIN, COLOR_ORDER>(leds, NUM_LEDS).setCorrection(TypicalLEDStrip);
  FastLED.setMaxPowerInVoltsAndMilliamps(5, 500);
  FastLED.setBrightness(BRIGHTNESS);
  FastLED.clear();
  FastLED.show();

  Wire1.setSDA(2);
  Wire1.setSCL(3);
  Wire1.begin();

  pca40.begin();
  pca40.setOscillatorFrequency(27000000);
  pca40.setPWMFreq(1600);

  pca41.begin();
  pca41.setOscillatorFrequency(27000000);
  pca41.setPWMFreq(50);

  Serial.println("STATUS HARDWARE: PCA9685 READY");

  targetAngle = 140;
  servoTargetPulse = map(targetAngle, 0, 180, PULSE_MIN, PULSE_MAX);
  servoCurrentPulse = servoTargetPulse; 
  uint16_t initialTicks = (uint16_t)((servoCurrentPulse * 4096.0) / 20000.0);
  pca41.setPWM(SERVO_CHANNEL, 0, initialTicks);
  Serial.println("[SERVO] Initialized directly to 153°");

  analogWriteResolution(12); 
  analogWriteFreq(20000);
  
  motorPinSetup(M7_CW);  motorPinSetup(M7_CCW);
  motorPinSetup(M8_CW);  motorPinSetup(M8_CCW);
  motorPinSetup(M9_CW);  motorPinSetup(M9_CCW);

  armMotorStop(M7_CW, M7_CCW);
  armMotorStop(M8_CW, M8_CCW);
  armMotorStop(M9_CW, M9_CCW);

  Serial2.setRX(5);
  Serial2.setTX(4);
  Serial2.begin(115200);
  Serial2.setTimeout(2);

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  triggerBuzzer(500);

  SPI1.setSCK(10); SPI1.setTX(11); SPI1.setRX(12);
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

// =====================
// LOOP
// =====================
void loop() {
  getNRFData();
  processRawEncoderBuffer();
  handleServoCommands();
  updateLEDs();
  updateArmSequenceStateMachine();
  handleManualArmCommands();

  moveServoSmooth(SERVO_CHANNEL, servoCurrentPulse, servoTargetPulse, SERVO_STEP_MS);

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
// MANUAL ARM COMMANDS (PURE OPEN LOOP)
// ==========================================
void handleManualArmCommands() {
  if (activeArmState != ARM_IDLE) {
    lastM8Command = receivedCommand; 
    return; 
  }
    // --- PWM5 -> M5 (pca40) ---
  // FIXED: Changed '=' to '>' to fix latching assignment bug
  if (data.pwm5 > 1) { 
    armMotorCW(M5_CW, M5_CCW, 2500);
  } else if (data.pwm5 < -1) {
    armMotorCCW(M5_CW, M5_CCW, 2500);
  } else {
    armMotorStop(M5_CW, M5_CCW); // Drop power entirely when stick is centered
  }
    // --- PWM6 -> M6 (pca40) ---
  // FIXED: Changed '=' to '>' to fix latching assignment bug
  if (data.pwm6 > 1) { 
    armMotorCW(M6_CW, M6_CCW, 2048);
  } else if (data.pwm6 < -1) {
    armMotorCCW(M6_CW, M6_CCW, 2048);
  } else {
    armMotorStop(M6_CW, M6_CCW); // Drop power entirely when stick is centered
  }
  
  // --- PWM7 -> M7 (Kickstart Method)
  static uint32_t motorStartTime = 0;
  
  if (data.pwm7 > 1) {
    if (motorStartTime == 0) motorStartTime = millis(); // Mark when we started pressing the button
    
    // Give it full 12V power for the first 150 milliseconds to break friction
    if (millis() - motorStartTime < 100) {
      armMotorCW(M7_CW, M7_CCW, 2048); 
    } else {
      armMotorCW(M7_CW, M7_CCW, 1300); // Drop to lower speed once it's already spinning
    }
  } 
  else if (data.pwm7 < -1) {
    if (motorStartTime == 0) motorStartTime = millis();
    
    if (millis() - motorStartTime < 100) {
      armMotorCCW(M7_CW, M7_CCW, 2048); 
    } else {
      armMotorCCW(M7_CW, M7_CCW, 1300); 
    }
  } 
  else {
    armMotorStop(M7_CW, M7_CCW); 
    motorStartTime = 0; // Reset the timer when stick is centered
  }
  
    // --- PWM8 -> M8 (Native Raspberry Pi GPIO Open Loop) ---
  // FIXED: Changed '=' to '>' to fix latching assignment bug
  if (data.pwm8 > 1) { 
    armMotorCW(M8_CW, M8_CCW, 3482);
  } else if (data.pwm8 < -1) {
    armMotorCCW(M8_CW, M8_CCW, 3482);
  } else {
    armMotorStop(M8_CW, M8_CCW); // Drop power entirely when stick is centered
  }

  // --- PWM9 -> M9 (Native Raspberry Pi GPIO Open Loop) ---
  if (data.pwm9 > 1) {
    armMotorCW(M9_CW, M9_CCW, 3482);
  } else if (data.pwm9 < -1) {
    armMotorCCW(M9_CW, M9_CCW, 3482);
  } else {
    armMotorStop(M9_CW, M9_CCW);
  }

  // // --- AuxCommand 15/16 -> M8 ---
  // if (receivedCommand != lastM8Command) {
  //   if (receivedCommand == 15) {
  //     isM8Moving = true;
  //     m8MoveTimer = millis();
  //     armMotorCCW(M8_CW, M8_CCW, 3482); 
  //   } 
  //   else if (receivedCommand == 16) {
  //     isM8Moving = true;
  //     m8MoveTimer = millis();
  //     armMotorCW(M8_CW, M8_CCW, 3482);
  //   }
  //   lastM8Command = receivedCommand;
  // }

  // if (isM8Moving && (millis() - m8MoveTimer >= 650)) {
  //   armMotorStop(M8_CW, M8_CCW);
  //   isM8Moving = false;
  // }
}

// ==========================================
// ARM MOTOR HELPERS (NATIVE RASPI ANALOGWRITE)
// ==========================================
void armMotorCW(uint8_t pinCW, uint8_t pinCCW, int speed) {
  if ((pinCW == M5_CW && pinCCW == M5_CCW) || (pinCW == M6_CW && pinCCW == M6_CCW)) {
    pca40.setPWM(pinCW, 0, speed); 
    pca40.setPWM(pinCCW, 0, 0);
  } else { 
    analogWrite(pinCW,  speed);
    analogWrite(pinCCW, 0);
  }
}

void armMotorCCW(uint8_t pinCW, uint8_t pinCCW, int speed) {
  if ((pinCW == M5_CW && pinCCW == M5_CCW) || (pinCW == M6_CW && pinCCW == M6_CCW)) {
    pca40.setPWM(pinCW, 0, 0); 
    pca40.setPWM(pinCCW, 0, speed);
  } else { 
    analogWrite(pinCW,  0);
    analogWrite(pinCCW, speed);
  }
}

void armMotorStop(uint8_t pinCW, uint8_t pinCCW) {
  if ((pinCW == M5_CW && pinCCW == M5_CCW) || (pinCW == M6_CW && pinCCW == M6_CCW)) {
    pca40.setPWM(pinCW, 0, 0); 
    pca40.setPWM(pinCCW, 0, 0);
  } else { 
    analogWrite(pinCW,  0);
    analogWrite(pinCCW, 0);
  }
}
// ==========================================
// STATE MACHINE ARM SEQUENCE
// ==========================================
void updateArmSequenceStateMachine() {
  if (activeArmState == ARM_IDLE) return;
  unsigned long now = millis();

  switch (activeArmState) {
    case STATE_S1_START:
      Serial.print("[Seq 1 PICK] Profile Box Tinggi: "); Serial.println(activeBoxHeight);
      receivedCommand = 10;
      armMotorCW(M7_CW, M7_CCW);
      armStateTimer  = now;
      isArmDelayPhase = false;
      activeArmState = STATE_S1_M7_PICK;
      break;

    case STATE_S1_M7_PICK:
      if (!isArmDelayPhase) {
        if (now - armStateTimer >= m7_cw_duration) {
          armMotorStop(M7_CW, M7_CCW);
          isArmDelayPhase = true;
          armDelayTimer   = now;
        }
      } else {
        if (now - armDelayTimer >= ARM_POST_MOVE_DELAY) {
          isArmDelayPhase = false;
          armMotorCW(M8_CW, M8_CCW, 3482);
          armStateTimer  = now;
          activeArmState  = STATE_S1_M8_TUTUP;
        }
      }
      break;

    case STATE_S1_M8_TUTUP:
      if (!isArmDelayPhase) {
        if (now - armStateTimer >= 650) {
          armMotorStop(M8_CW, M8_CCW);
          isArmDelayPhase = true;
          armDelayTimer   = now;
        }
      } else {
        if (now - armDelayTimer >= ARM_POST_MOVE_DELAY) {
          isArmDelayPhase = false;
          armMotorCCW(M9_CW, M9_CCW, 3482);
          armStateTimer  = now;
          activeArmState  = STATE_S1_M9_NAIK;
        }
      }
      break;

    case STATE_S1_M9_NAIK:
      if (!isArmDelayPhase) {
        if (now - armStateTimer >= 210) {
          armMotorStop(M9_CW, M9_CCW);
          isArmDelayPhase = true;
          armDelayTimer   = now;
        }
      } else {
        if (now - armDelayTimer >= ARM_POST_MOVE_DELAY) {
          isArmDelayPhase = false;
          armMotorCCW(M7_CW, M7_CCW);
          armStateTimer  = now;
          activeArmState  = STATE_S1_M7_BELAKANG;
        }
      }
      break;

    case STATE_S1_M7_BELAKANG:
      if (now - armStateTimer >= m7_ccw_duration) {
        armMotorStop(M7_CW, M7_CCW);
        activeArmState = STATE_S0_START;
      }
      break;

    case STATE_S0_START:
      armStateTimer  = now;
      activeArmState = STATE_S0_M7_DROP;
      break;

    case STATE_S0_M7_DROP: {
      if (now - armStateTimer >= 1000) { 
        isArmDelayPhase = true;
        armDelayTimer   = now;
        armStateTimer   = now; 
        activeArmState  = STATE_S0_M8_BUKA;
      }
      break;
    }

    case STATE_S0_M8_BUKA:
      if (isArmDelayPhase) {
        if (now - armDelayTimer >= ARM_POST_MOVE_DELAY) {
          isArmDelayPhase = false;
          armMotorCCW(M8_CW, M8_CCW, 3482);
          armStateTimer = now;
        }
      } else {
        if (now - armStateTimer >= 411) {
          armMotorStop(M8_CW, M8_CCW);
          activeArmState = ARM_IDLE;
        }
      }
      break;

    default: activeArmState = ARM_IDLE; break;
  }
}

// ==========================================
// TARGET RAMPING (M1-M4)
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
// NRF24 DATA
// ==========================================
bool hasReceivedFirstPacket = false;
int packetCount = 0;  

void getNRFData() {
  if (radio.available()) {
    radio.read(&data, sizeof(data));
    
    packetCount++;
    if (packetCount >= 5) hasReceivedFirstPacket = true;  
    
    reqTarget1 = data.w1;
    reqTarget2 = data.w2;
    reqTarget3 = data.w3;
    reqTarget4 = data.w4;
    receivedCommand = data.auxCommand;
    lastReceiveTime = millis();

    if (receivedCommand == 99) {
      usePID = true;
    } else if (receivedCommand == 98) {
      usePID = false;
    } else if (receivedCommand == 2 || receivedCommand == 3) {
      uint8_t header = 0x55;
      Serial2.write(header);
      Serial2.write((uint8_t)receivedCommand);
    }
  }

  if (millis() - lastReceiveTime > timeout) {
    reqTarget1 = reqTarget2 = reqTarget3 = reqTarget4 = 0;
    data.pwm5 = data.pwm6 = data.pwm7 = data.pwm8 = data.pwm9 = 0;
    integ1 = integ2 = integ3 = integ4 = 0;
    prevErr1 = prevErr2 = prevErr3 = prevErr4 = 0;
    receivedCommand = 10; data.servoCommand = 10; activeArmState = ARM_IDLE;
  }
}

// ==========================================
// ENCODER BUFFER
// ==========================================
void processRawEncoderBuffer() {
  if (Serial2.available() >= (int)(sizeof(EncoderData) + 1)) {
    if (Serial2.peek() == 0xAA) {
      Serial2.read(); 
      EncoderData enc;
      Serial2.readBytes((byte*)&enc, sizeof(EncoderData));
      rawC1 = enc.c1;
      rawC2 = enc.c2;
      rawC3 = enc.c3;
      rawC4 = enc.c4;
      rawC5 = enc.c5;
      rawC6 = enc.c6;
      rawC7 = enc.c7;  
    } else {
      Serial2.read(); 
    }
  }
}

// ==========================================
// CALCULATE RPM (M1-M4)
// ==========================================
void calculateSynchronizedRPM() {
  const float dt = 0.020f;
  long d1 = rawC1 - lastC1;
  long d2 = rawC2 - lastC2;
  long d3 = rawC3 - lastC3;
  long d4 = rawC4 - lastC4;
  lastC1 = rawC1; lastC2 = rawC2; lastC3 = rawC3; lastC4 = rawC4;

  float raw_rpm1 = ((float)d1 / dt) * wheelFactor;
  float raw_rpm2 = ((float)d2 / dt) * wheelFactor;
  float raw_rpm3 = ((float)d3 / dt) * wheelFactor;
  float raw_rpm4 = ((float)d4 / dt) * wheelFactor;
  
  const float MAX_VALID_RPM = 500.0f;
  if (abs(raw_rpm1) > MAX_VALID_RPM) raw_rpm1 = 0;
  if (abs(raw_rpm2) > MAX_VALID_RPM) raw_rpm2 = 0;
  if (abs(raw_rpm3) > MAX_VALID_RPM) raw_rpm3 = 0;
  if (abs(raw_rpm4) > MAX_VALID_RPM) raw_rpm4 = 0;

  rpm1 = (0.3f * raw_rpm1) + (0.7f * rpm1);
  rpm2 = (0.3f * raw_rpm2) + (0.7f * rpm2);
  rpm3 = (0.3f * raw_rpm3) + (0.7f * rpm3);
  rpm4 = (0.3f * raw_rpm4) + (0.7f * rpm4);
}

// ==========================================
// PID COMPUTATION
// ==========================================
float computePID(float target, float actual, float &prevErr, float &integ, PIDGains gains) {
  float dt  = 0.020f;
  float err = target - actual;
  integ    += err * dt;
  if (gains.ki != 0) {
    float maxInteg = 425.0f / gains.ki;
    integ = constrain(integ, -maxInteg, maxInteg);
  }
  float deriv  = (err - prevErr) / dt;
  float output = (gains.kf * target) + (gains.kp * err) + (gains.ki * integ) + (gains.kd * deriv);
  prevErr = err;
  return constrain(output, -425.0f, 425.0f);
}

// ==========================================
// MOTOR WRITE
// ==========================================
void motorWrite(float pwmVal, int pinA, int pinB) {
  int val = constrain((int)abs(pwmVal), 0, 3482);
  const int MIN_PWM = 300;
  if (val > 0 && val < MIN_PWM) val = MIN_PWM;

  if (pwmVal > 2) {
      pca40.setPWM(pinA, 0, val); pca40.setPWM(pinB, 0, 0);
  } else if (pwmVal < -2) {
      pca40.setPWM(pinA, 0, 0); pca40.setPWM(pinB, 0, val);
  } else {
      pca40.setPWM(pinA, 0, 0); pca40.setPWM(pinB, 0, 0);
  }
}

// ==========================================
// RUN PID (M1-M4 + M5/M6 direct)
// ==========================================
void runPID() {
  const float RPM_DEADZONE = 8.0f;
  if (abs(target1) < RPM_DEADZONE) { target1 = 0; integ1 = 0; prevErr1 = 0; }
  if (abs(target2) < RPM_DEADZONE) { target2 = 0; integ2 = 0; prevErr2 = 0; }
  if (abs(target3) < RPM_DEADZONE) { target3 = 0; integ3 = 0; prevErr3 = 0; }
  if (abs(target4) < RPM_DEADZONE) { target4 = 0; integ4 = 0; prevErr4 = 0; }

  float pwm1, pwm2, pwm3, pwm4;
  if (usePID) {
    pwm1 = computePID(target1, rpm1, prevErr1, integ1, m1_gains) * RPM_TO_PWM;
    pwm2 = computePID(target2, rpm2, prevErr2, integ2, m2_gains) * RPM_TO_PWM;
    pwm3 = computePID(target3, rpm3, prevErr3, integ3, m3_gains) * RPM_TO_PWM;
    pwm4 = computePID(target4, rpm4, prevErr4, integ4, m4_gains) * RPM_TO_PWM;
  } else {
    pwm1 = target1 * RPM_TO_PWM;
    pwm2 = target2 * RPM_TO_PWM;
      if(pwm2<955.7 && pwm2>2){
        pwm2=324.26+((pwm2/4095)*(955.7-307.2));
      }
    pwm3 = target3 * RPM_TO_PWM;
    pwm4 = target4 * RPM_TO_PWM;
  }

  if (target1 == 0) pwm1 = 0;
  if (target2 == 0) pwm2 = 0;
  if (target3 == 0) pwm3 = 0;
  if (target4 == 0) pwm4 = 0;

  motorWrite(pwm1, M1_CW, M1_CCW);
  motorWrite(pwm2, M2_CW, M2_CCW);
  motorWrite(pwm3, M3_CW, M3_CCW);
  motorWrite(pwm4, M4_CW, M4_CCW);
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
    "sCmd:%d | aCmd:%d | PID:%s | TargetAngle:%d | T:%.1f,%.1f,%.1f,%.1f | R:%.1f,%.1f,%.1f,%.1f"
    " | M5:%.1d | M6:%.1d | M7:%d | M8:%d | M9:%d | ArmState:%d\n",
    data.servoCommand, receivedCommand, usePID ? "ON" : "OFF", targetAngle,
    target1, target2, target3, target4,
    rpm1, rpm2, rpm3, rpm4,
    data.pwm5, data.pwm6, data.pwm7,
    data.pwm8, data.pwm9, (int)activeArmState
  );
}

void triggerBuzzer(int durationMs) {
  digitalWrite(BUZZER_PIN, HIGH);
  buzzerEndTime = millis() + durationMs;
}
void updateBuzzer() {
  if (millis() > buzzerEndTime) { digitalWrite(BUZZER_PIN, LOW); }
}

// ==========================================
// FASTLED LOGIC
// ==========================================
void updateLEDs() {
  if (millis() - lastLedUpdate >= LED_INTERVAL) {
    lastLedUpdate = millis();
    bool isConnected = (millis() - lastReceiveTime <= timeout);
    if (receivedCommand == 81) {
      uint8_t blink = (millis() / 1000) % 2 == 0 ? 255 : 0;
      fill_solid(leds, NUM_LEDS, CRGB(0, blink, 0));
    }else if(receivedCommand == 82){
      uint8_t blink = (millis() / 1000) % 2 == 0 ? 127 : 0;
      fill_solid(leds, NUM_LEDS, CRGB(blink, 0, blink));
    }else if(isConnected && usePID){        
      uint8_t wave = beatsin8(1, 50, 255);
      fill_solid(leds, NUM_LEDS, CHSV(171, 255, wave)); 
    }else if(isConnected && !usePID){
      uint8_t wave = beatsin8(1, 50, 255);
      fill_solid(leds, NUM_LEDS, CHSV(128, 255, wave));
    } else {
      uint8_t wave = beatsin8(1, 50, 255);
      fill_solid(leds, NUM_LEDS, CHSV(0, 255, wave));
    }
    FastLED.show();
  }
}
// ==========================================
// SERVO LOGIC 3-WAY DISCRETE MAPPER (PCA41 ch0 — untuk aktuator lain)
// ==========================================
void handleServoCommands() {
  if (data.servoCommand == 11) {
    targetAngle = 68;
    targetAngle = constrain(targetAngle, 0, 180);
    servoTargetPulse = map(targetAngle, 0, 180, PULSE_MIN, PULSE_MAX);
    receivedCommand = 10; 
  } 
  else if (data.servoCommand == 12) {
    targetAngle = 87;
    targetAngle = constrain(targetAngle, 0, 180);
    servoTargetPulse = map(targetAngle, 0, 180, PULSE_MIN, PULSE_MAX);
    receivedCommand = 10;
  } 
  else if (data.servoCommand == 13) {
    targetAngle = 137;
    targetAngle = constrain(targetAngle, 0, 180);
    servoTargetPulse = map(targetAngle, 0, 180, PULSE_MIN, PULSE_MAX);
    receivedCommand = 10;
  }

  if (millis() - lastManualTick >= 35) {
    lastManualTick = millis();
    if (data.servoCommand == 18) {
      targetAngle = constrain(targetAngle + 1, 0, 180);
      servoTargetPulse = map(targetAngle, 0, 180, PULSE_MIN, PULSE_MAX);
    } else if (data.servoCommand == 19) {
      targetAngle = constrain(targetAngle - 1, 0, 180);
      servoTargetPulse = map(targetAngle, 0, 180, PULSE_MIN, PULSE_MAX);
    }
  }
}
void moveServoSmooth(uint8_t channel, int &currentPulse, int targetPulse, unsigned long stepDelayMs) {
  static unsigned long lastServoStepTime = 0;
  unsigned long now = millis();

  targetPulse = constrain(targetPulse, PULSE_MIN, PULSE_MAX);
  targetPulse = (targetPulse/2)*2;

  if (now - lastServoStepTime >= stepDelayMs && currentPulse != targetPulse) {
    lastServoStepTime = now;

    if (currentPulse < targetPulse) {
      currentPulse += 2;
    } else {
      currentPulse -= 2;
    }

    uint16_t pcaTicks = (uint16_t)((currentPulse * 4096.0) / 20000.0);
    pca41.setPWM(channel, 0, pcaTicks);
  }
}
