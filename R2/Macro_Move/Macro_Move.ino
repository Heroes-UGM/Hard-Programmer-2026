#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <Encoder.h>
#include <FastLED.h>

/* =========================================================
   ================= ODOMETRY TOGGLE =======================
   ========================================================= */
bool USE_DEADWHEELS = true;

/* =========================================================
   ================= HARDWARE CONFIG =======================
   ========================================================= */
Adafruit_PWMServoDriver pca40 = Adafruit_PWMServoDriver(0x40);
Adafruit_PWMServoDriver pca60 = Adafruit_PWMServoDriver(0x60); // Servo & Secondary Motor PCA

int M1A = 11; // Front Left
int M1B = 14;
int M2A = 13 ; // Front Right
int M2B = 12;
int M3A = 15; // Rear Right
int M3B = 10;
int M4A = 4 ; // Rear Left
int M4B = 9 ;

uint8_t M8A = 5 ;//Liftng depan
uint8_t M8B = 8 ;
uint8_t M9A = 6 ;// Lifting belakang
uint8_t M9B = 7 ;

// DC Motors (M5 & M6) Channels on pca60
#define M5A 11 
#define M5B 10
#define M6A 13
#define M6B 8

Encoder encM1(11, 10);
Encoder encM2(8, 9);   
Encoder encM3(6, 7);   
Encoder encM4(5, 4);   

Encoder encD1(28, 29); // X (Strafe) 36 37
Encoder encD2(36, 37); // Y (Forward) 28 29

uint8_t frontPneumatic = 23;
uint8_t backPneumatic  = 22;

/* =========================================================
   ================= SERVO CONFIGURATION ===================
   ========================================================= */
#define SERVOMIN  102
#define SERVOMAX  512 
#define SERVO_FREQ 50 

#define PIN_GRIP 0
#define PIN_ARM_SPEAR 1
#define ASME_SERVO_PIN 4
#define SERVO_PHYSICAL_MAX 300 
#define SOFTWARE_LIMIT_MAX 300

// Calibration for standard servos
int gripOpen  = 155;
int gripClose = 55;
int armUp     = 0;
int armDown   = 90;
int currentGripAngle = 155;
int currentArmAngle = 0;

int targetGripAngle = 155;  
int targetArmAngle = 0;
unsigned long lastBaseServoTime = 0;
const unsigned long SERVO_STEP_DELAY = 15;
// Speed control: 15ms per 1-degree increment

int servoState = 0; 
unsigned long servoTimer = 0;

/* =========================================================
   ================= FEEDBACK (LED & BUZZER) ===============
   ========================================================= */
#define LED_PIN     14
#define NUM_LEDS    57
#define BRIGHTNESS  85
#define LED_TYPE    WS2812B
#define COLOR_ORDER GRB
#define BUZZER_PIN  17

CRGB leds[NUM_LEDS];
unsigned long buzzerEndTime = 0;

// Global vazriables for Python Serial LED Control overrides
int customLedMode = 0;    // 0 = Auto/Chassis state, 1 = Manual override from Python
uint8_t customR = 0;
uint8_t customG = 0;
uint8_t customB = 0;

enum RobotState { IDLE, FORWARD_BACK, STRAFE, TURNING, STABILIZING, ESTOP };
RobotState currentState = IDLE;

/* =========================================================
   ================= CONSTANTS & GEOMETRY ==================
   ========================================================= */
const float MOTOR_PPR = 7.0;
const float GEAR_RATIO = 19.2;
const float MTICKS_PER_REV = (MOTOR_PPR * 4.0) * GEAR_RATIO;
const float DTICKS_PER_REV = 2000.0;
float L = 0.21; 
float W = 0.29;

float MotorR = 0.0475; 
float DeadR  = 0.03;
const float MOTOR_SCALE = (2.0 * PI * MotorR) / MTICKS_PER_REV;
const float DEAD_SCALE  = (2.0 * PI * DeadR) / (DTICKS_PER_REV * 4.0);

const float DW_OFFSET_X = -0.07;
const float DW_OFFSET_Y = -0.03; 

const float MAX_RPM = 425.0;
const int MAX_PWM = 3482;
const long IMU_BAUD_RATE = 9600;
float SPEED_LIMIT = 220.0;

/* =========================================================
   ================= GLOBAL RELATIVE STATE =================
   ========================================================= */
unsigned long lastEncoderTime = 0;
const int INTERVAL = 20; 

// Base Trajectory Variables
float prevErr1 = 0, prevErr2 = 0, prevErr3 = 0, prevErr4 = 0;
float integral1 = 0, integral2 = 0, integral3 = 0, integral4 = 0;
float outRpm1 = 0, outRpm2 = 0, outRpm3 = 0, outRpm4 = 0;
float target_forward = 0, target_strafe = 0, target_turn = 0;
float acc_forward = 0, acc_strafe = 0, acc_theta = 0;
float Vx = 0, Vy = 0, Wz = 0;
float current_Vx = 0, current_Vy = 0, current_Wz = 0;
float target_Vx = 0, target_Vy = 0, target_Wz = 0;
float w1 = 0, w2 = 0, w3 = 0, w4 = 0;
float rpmM1 = 0, rpmM2 = 0, rpmM3 = 0, rpmM4 = 0;
long lastPosM1 = 0, lastPosM2 = 0, lastPosM3 = 0, lastPosM4 = 0;
long lastD1 = 0, lastD2 = 0;
float imu_yaw_deg = 0;
float imu_yaw_rad = 0;
float prev_imu_yaw_rad = 0;

// PID Constants for M1 (Front Left)
float Kp1 = 1.15, Ki1 = 0.23, Kd1 = 0.1;
// PID Constants for M2 (Front Right)
float Kp2 = 1.30, Ki2 = 0.75, Kd2 = 0.18;
// PID Constants for M3 (Rear Right)
float Kp3 = 1.15, Ki3 = 0.23, Kd3 = 0.1;
// PID Constants for M4 (Rear Left)
float Kp4 = 1.15, Ki4 = 0.23, Kd4 = 0.1;
//1.8/0.02/0.1

// ── World-frame odom (NEW) ──────────────────────────────
float odom_x     = 0.0;
float odom_y     = 0.0;
float odom_theta = 0.0;   // set directly from IMU each tick

// ── IMU boot-angle zeroing (NEW) ───────────────────────
float imu_offset_rad          = 0.0;
bool  is_imu_offset_initialized = false;

// ── Skew correction for strafe dead wheel (NEW) ────────
const float STRAFE_SKEW_FACTOR = 0.0f;  // tune on hardware

uint8_t imuBuffer[11];
uint8_t imuIndex = 0;

bool eStopActive = false;
unsigned long settlingStartTime = 0;
// --- STATE MACHINE CHASSIS MACRO M ---
bool runningMacroM = false;
int macroStep = 0;
unsigned long macroTimer = 0;
// --- STATE MACHINE CHASSIS MACRO N ---
bool runningMacroN = false;
int macroStepN = 0;
unsigned long macroTimerN = 0;
// --- MANUAL CONTROL TIMER VARIABLES (M5 & M6) ---
unsigned long m5ManualStart = 0;
unsigned long m6ManualStart = 0;
bool m5ManualRunning = false;
bool m6ManualRunning = false;

// --- M7 (PG45) CLOSED-LOOP POSITION HOLD ---
// M7 replaces ASME servo: holds last encoder position when stopped
long   m7TargetPos      = 0;      // encoder counts to hold
bool   m7HoldActive     = false;  // true = PID position hold engaged
bool   m7Running        = false;  // true = open-loop drive active

// M7 PID gains  (tune Kp first; Ki/Kd start small)
float  M7_Kp = 6.0;
float  M7_Ki = 0.08;
float  M7_Kd = 0.25;

float  m7_prevErr    = 0;
float  m7_integral   = 0;
unsigned long m7LastPidTime = 0;

// M7 motor PWM limits on pca60
const int M7_HOLD_PWM_MAX  = 2000;   // max PWM while holding
const int M7_MIN_HOLD_PWM  = 120;    // dead-band minimum
const int M7_HOLD_DEADBAND = 5;      // encoder counts = "close enough"

// --- NON-BLOCKING ASME STATE VARIABLES ---
int currentAsmeAngle = 25;
int targetAsmeAngle = 150;
int currentPulse = 102; 
int targetPulse = 102;
int stepDir = 1;
bool isServoMoving = false;
unsigned long lastServoStepTime = 0;
int customStepDelay = 0; 

// --- NON-BLOCKING ARM SEQUENCE STATE MACHINE ---
enum ArmSequenceState {
  ARM_IDLE,
  
  // Sequence 1: Grab Put Up
  STATE_S1_START,
  STATE_S1_M5_TURUN,
  STATE_S1_ASME_45,
  STATE_S1_M5_NAIK,
  STATE_S1_M6_TUTUP,
  STATE_S1_ASME_208,
  STATE_S1_M6_BUKA,

  // Sequence 2: Arm Down Without Box
  STATE_S2_START,
  STATE_S2_ASME_0,
  STATE_S2_M5_NAIK,

  // Sequence 3: Grab Box on Robot
  STATE_S3_START,
  STATE_S3_ASME_208,
  STATE_S3_M5_TURUN,
  STATE_S3_M6_TUTUP,
  STATE_S3_ASME_180,
  STATE_S3_M5_CCW_LONG,

  // Sequence 4: Place Box
  STATE_S4_START,
  STATE_S4_M6_BUKA,
  STATE_S4_M5_CW_LONG,

  // Sequence 5: Grab Box Only
  STATE_S5_START,
  STATE_S5_M5_TURUN,
  STATE_S5_ASME_45,
  STATE_S5_M6_TUTUP,
  STATE_S5_M5_NAIK,
  STATE_S5_ASME_0,

  // Sequence 6: Prepare Box From Down
  STATE_S6_START,
  STATE_S6_ASME_150,
  STATE_S6_M5_CCW_LONG,
  STATE_S6_ASME_215
};
ArmSequenceState activeArmState = ARM_IDLE;
unsigned long armStateTimer = 0; 

bool isArmDelayPhase = false;
unsigned long armDelayTimer = 0;
const unsigned long POST_MOVE_DELAY = 500; 

// ==============================================================================
// NEW LIFTING SYSTEM CONFIGURATION (Motor + Pneumatic)
// ==============================================================================
const int LIFT_MAX_PWM = 2000; // User defined limit for lift

// Encoders (Teensy Pins)
Encoder encFront(3, 2);
Encoder encBack(27, 26);

// Teensy Pins for Pneumatics
const int FRONT_PNEUMATIC_PIN = 23;
const int BACK_PNEUMATIC_PIN = 22;

// Sequence Timings
const unsigned long PNEUMATIC_DELAY = 250; 
const unsigned long TIME_SEQUENCE_DURATION = 1300; 

// ==============================================================================
// System State Management
// ==============================================================================
enum SystemState {
  STATE_IDLE,
  STATE_MANUAL,
  STATE_MANUAL_POS, 
  
  // Encoder Sequence States
  STATE_SEQ_LIFT_MOVING,
  STATE_SEQ_LIFT_HOLDING,
  STATE_SEQ_RETRACT_WAIT_PNEUMATIC,
  STATE_SEQ_RETRACT_MOVING,
  STATE_SEQ_RETRACT_HOLDING,
  
  // Time-Based Sequence States
  STATE_SEQ_TIME_LIFT_MOVING,
  STATE_SEQ_TIME_LIFT_HOLDING,           
  STATE_SEQ_TIME_RETRACT_WAIT_PNEUMATIC,
  STATE_SEQ_TIME_RETRACT_MOVING,
  STATE_SEQ_TIME_RETRACT_HOLDING         
};

// Function Prototypes
void processIMU();               
void readEncodersAndFuse();      
void positionController();       
void mecanumControl();           
void pidCalculation();           
void outputMotors();
void readInput();
void driveMotor(uint8_t chA, uint8_t chB, float rpm);
void updateArmSequenceStateMachine();
void runMotorCW(uint8_t pinA, uint8_t pinB);
void runMotorCCW(uint8_t pinA, uint8_t pinB);
void stopMotor(uint8_t pinA, uint8_t pinB);
void printCommandMenu();
void moveAsmeServoNonBlocking(int targetAngle, int speedOverride= 0);

/* =========================================================
   ================= UTILITIES & SEQUENCES =================
   ========================================================= */
void triggerBuzzer(int durationMs) {
  digitalWrite(BUZZER_PIN, HIGH);
  buzzerEndTime = millis() + durationMs;
}

void updateBuzzer() {
  if (millis() > buzzerEndTime) { digitalWrite(BUZZER_PIN, LOW);
  }
}

void startRelativeMove(float fwd_delta, float strf_delta, float turn_delta) {
  target_forward = acc_forward + fwd_delta;
  target_strafe  = acc_strafe  + strf_delta;
  target_turn    = acc_theta   + turn_delta;
  settlingStartTime = 0;
  
  if      (abs(turn_delta)  > 0.05)       currentState = TURNING;
  else if (abs(strf_delta)  > abs(fwd_delta))   currentState = STRAFE;
  else                               currentState = FORWARD_BACK;
}

void moveServo(uint8_t pin, int targetAngle) {
  targetAngle = constrain(targetAngle, 0, 180);
  if (pin == PIN_GRIP) targetGripAngle = targetAngle;
  if (pin == PIN_ARM_SPEAR) targetArmAngle = targetAngle;
}

void moveSpearServo() {
  unsigned long now = millis();
  
  if (now - lastBaseServoTime >= SERVO_STEP_DELAY) {
    lastBaseServoTime = now;
    if (currentGripAngle != targetGripAngle) {
      if (currentGripAngle < targetGripAngle) currentGripAngle++;
      else currentGripAngle--;
      
      int pulse = map(currentGripAngle, 0, 180, SERVOMIN, SERVOMAX);
      pca60.setPWM(PIN_GRIP, 0, pulse);
    }
    
    if (currentArmAngle != targetArmAngle) {
      if (currentArmAngle < targetArmAngle) currentArmAngle++;
      else currentArmAngle--;
      
      int pulse = map(currentArmAngle, 0, 180, SERVOMIN, SERVOMAX);
      pca60.setPWM(PIN_ARM_SPEAR, 0, pulse);
    }
  }
}

void smoothServoWait(uint8_t pin, int startAngle, int endAngle, uint32_t speedDelay) {
  if (startAngle == endAngle) return;
  startRelativeMove(0, 0, 0);   
  int step = (startAngle < endAngle) ? 1 : -1;
  for (int pos = startAngle; pos != endAngle + step; pos += step) {
    int pulseLength = map(pos, 0, 180, SERVOMIN, SERVOMAX);
    pca60.setPWM(pin, 0, pulseLength);

    unsigned long t = millis();
    while (millis() - t < speedDelay) {
      processIMU();
      readEncodersAndFuse();        
      readInput(); 
      driveMotor(M1A, M1B, 0);
      driveMotor(M2A, M2B, 0);
      driveMotor(M3A, M3B, 0);
      driveMotor(M4A, M4B, 0);
      if(eStopActive) return;
    }
  }
  if (pin == PIN_GRIP) currentGripAngle = endAngle;
  if (pin == PIN_ARM_SPEAR) currentArmAngle = endAngle;
}

/* =========================================================
   ================= FEEDBACK & SENSORS ====================
   ========================================================= */
void updateLEDs() {
  static unsigned long lastLedUpdate = 0;
  if (millis() - lastLedUpdate > 30) { 
    lastLedUpdate = millis();
    
    if (eStopActive) {
      uint8_t blink = (millis() / 250) % 2 == 0 ? 255 : 0;
      fill_solid(leds, NUM_LEDS, CRGB(blink, 0, 0));
    }
    else if (customLedMode == 1) {
      fill_solid(leds, NUM_LEDS, CRGB(customR, customG, customB));
    }
    else if (customLedMode == 2) {
      uint8_t blinkR = (millis() / 250) % 2 == 0 ? customR : 0;
      uint8_t blinkG = (millis() / 250) % 2 == 0 ? customG : 0;
      uint8_t blinkB = (millis() / 250) % 2 == 0 ? customB : 0;
      fill_solid(leds, NUM_LEDS, CRGB(blinkR, blinkG, blinkB));
    }
    else if (customLedMode == 3) {
      uint8_t breath = beatsin8(20, 60, 255);
      fill_solid(leds, NUM_LEDS, CHSV(96, 255, breath)); 
    }
    else if (currentState == IDLE) {
      uint8_t breath = beatsin8(20, 60, 255);
      fill_solid(leds, NUM_LEDS, CHSV(96, 255, breath));  
    } 
    else if (currentState == FORWARD_BACK) { fill_solid(leds, NUM_LEDS, CRGB::Blue);
    }
    else if (currentState == STRAFE) { fill_solid(leds, NUM_LEDS, CRGB::Yellow);
    }
    else if (currentState == TURNING) { fill_solid(leds, NUM_LEDS, CRGB::Purple);
    }
    else if (currentState == STABILIZING) {
      uint8_t pulse = beatsin8(90, 100, 255);
      fill_solid(leds, NUM_LEDS, CHSV(32, 255, pulse)); 
    }
    FastLED.show();
  }
}

void processIMU() {
  while (Serial6.available()) {
    uint8_t b = Serial6.read();
    if (imuIndex == 0) {
      if (b == 0x55) { imuBuffer[0] = b; imuIndex = 1; }
    } else {
      imuBuffer[imuIndex++] = b;
      if (imuIndex == 11) {
        imuIndex = 0;
        uint8_t sum = 0;
        for (int i = 0; i < 10; i++) sum += imuBuffer[i];

        if (sum == imuBuffer[10] && imuBuffer[1] == 0x53) {
          short yaw_raw = (short)((imuBuffer[7] << 8) | imuBuffer[6]);
          imu_yaw_deg   = (yaw_raw / 32768.0f) * 180.0f;
          float raw_yaw = imu_yaw_deg * (PI / 180.0f);

          // ── NEW: capture boot angle once, subtract forever ──
          if (!is_imu_offset_initialized) {
            imu_offset_rad          = raw_yaw;
            is_imu_offset_initialized = true;
          }

          float relative_yaw = raw_yaw - imu_offset_rad;
          while (relative_yaw >  PI) relative_yaw -= 2.0f * PI;
          while (relative_yaw < -PI) relative_yaw += 2.0f * PI;

          imu_yaw_rad = relative_yaw;   // now 0.0 at boot regardless of robot orientation
        }
      }
    }
  }
}

void readEncodersAndFuse() {
  unsigned long currentTime = millis();
  unsigned long deltaTime   = currentTime - lastEncoderTime;

  if (deltaTime >= INTERVAL) {

    long posM1 = encM1.read(); long posM2 = encM2.read();
    long posM3 = encM3.read(); long posM4 = encM4.read();
    long d1 = encD1.read();    long d2 = encD2.read();

    long dm1 = posM1 - lastPosM1; long dm2 = posM2 - lastPosM2;
    long dm3 = posM3 - lastPosM3; long dm4 = posM4 - lastPosM4;
    long dd1 = d1 - lastD1;       long dd2 = d2 - lastD2;

    lastPosM1 = posM1; lastPosM2 = posM2;
    lastPosM3 = posM3; lastPosM4 = posM4;
    lastD1 = d1; lastD2 = d2;

    rpmM1 = ((float)dm1 / MTICKS_PER_REV) * (60000.0 / deltaTime);
    rpmM2 = ((float)dm2 / MTICKS_PER_REV) * (60000.0 / deltaTime);
    rpmM3 = ((float)dm3 / MTICKS_PER_REV) * (60000.0 / deltaTime);
    rpmM4 = ((float)dm4 / MTICKS_PER_REV) * (60000.0 / deltaTime);

    // ── HEADING ─────────────────────────────────────────────────────────
    float dTheta = imu_yaw_rad - prev_imu_yaw_rad;
    while (dTheta >  PI) dTheta -= 2.0f * PI;
    while (dTheta < -PI) dTheta += 2.0f * PI;
    prev_imu_yaw_rad = imu_yaw_rad;

    acc_theta   += dTheta;            // relative system (unchanged)
    odom_theta   = imu_yaw_rad;       // world odom: set directly, never drifts

    // ── DISPLACEMENT ─────────────────────────────────────────────────────
    float dX_forward = 0.0f;
    float dY_rel     = 0.0f;   // body-frame lateral  → feeds acc_strafe
    float dY_world   = 0.0f;   // ROS convention (+Y = left) → feeds odom_y

    bool pneumaticsDeployed = digitalRead(frontPneumatic) || digitalRead(backPneumatic);

    if (USE_DEADWHEELS && !pneumaticsDeployed) {
      float rawStrafe  = dd1 * DEAD_SCALE;
      float rawForward = dd2 * DEAD_SCALE;

      rawStrafe -= (rawForward * STRAFE_SKEW_FACTOR);   // cross-talk removal

      dX_forward = rawForward - (dTheta * DW_OFFSET_Y);
      dY_rel     = rawStrafe  - (dTheta * DW_OFFSET_X);
      dY_world   = -dY_rel;    // negate: D1 reads + when going right, ROS +Y is left
    }
    else {
      float dist_FL = dm1 * MOTOR_SCALE; float dist_FR = dm2 * MOTOR_SCALE;
      float dist_RR = dm3 * MOTOR_SCALE; float dist_RL = dm4 * MOTOR_SCALE;

      dX_forward = ( dist_FL + dist_FR + dist_RL + dist_RR) / 4.0f;
      dY_rel     = ( dist_FL - dist_FR - dist_RL + dist_RR) / 4.0f;
      dY_world   = -dY_rel;
    }

    // ── RELATIVE ACCUMULATORS (positionController unchanged) ─────────────
    acc_forward += dX_forward;
    acc_strafe  += dY_rel;

    // ── WORLD-FRAME INTEGRATION (NEW) ────────────────────────────────────
    odom_x += dX_forward * cos(odom_theta) - dY_world * sin(odom_theta);
    odom_y += dX_forward * sin(odom_theta) + dY_world * cos(odom_theta);

    lastEncoderTime = currentTime;
  }
}
/* =========================================================
   ============== RELATIVE TRAPEZOIDAL PID =================
   ========================================================= */
void positionController() {
  if (eStopActive) {
    Vx = 0;
    Vy = 0; Wz = 0;
    current_Vx = 0; current_Vy = 0; current_Wz = 0;
    currentState = ESTOP;
    return;
  }

  float err_forward = target_forward - acc_forward;
  float err_strafe  = target_strafe  - acc_strafe;
  float err_turn = target_turn - acc_theta;
  while (err_turn > PI) err_turn -= 2.0 * PI;
  while (err_turn < -PI) err_turn += 2.0 * PI;

  float Kp_forward = 140.0;
  float Kp_strafe  = 170.0;
  float Kp_ang     = 180.0;
  
  float target_Vy = err_forward * Kp_forward;
  float target_Vx = err_strafe  * Kp_strafe;   
  float target_Wz = err_turn * Kp_ang;

  float distanceErr = sqrt((err_forward * err_forward) + (err_strafe * err_strafe));

  float DECEL_FACTOR = 350.0;
  float dist_speed_limit = sqrt(2.0 * DECEL_FACTOR * distanceErr);
  float dynamic_speed_limit = min(SPEED_LIMIT, max(15.0f, dist_speed_limit)); 

  float target_mag = sqrt(target_Vx*target_Vx + target_Vy*target_Vy);
  if (target_mag > dynamic_speed_limit) {
    target_Vx = (target_Vx / target_mag) * dynamic_speed_limit;
    target_Vy = (target_Vy / target_mag) * dynamic_speed_limit;
  }
  target_Wz = constrain(target_Wz, -dynamic_speed_limit, dynamic_speed_limit);
  if (distanceErr < 0.01 && abs(err_turn) < (0.9 * (PI / 180.0))) { 
   currentState = IDLE;
   target_Vx = 0; target_Vy = 0; target_Wz = 0;
   settlingStartTime = 0;
  } 
  else if (distanceErr < 0.015 && abs(err_turn) < (1.5 * (PI / 180.0))) {
   currentState = STABILIZING;
   if (settlingStartTime == 0) settlingStartTime = millis();
   else if (millis() - settlingStartTime > 600) { 
      startRelativeMove(0, 0, 0);
      target_Vx = 0; target_Vy = 0; target_Wz = 0;
      currentState = IDLE;
   }
  }
  else {
     settlingStartTime = 0;
    if (abs(err_turn) > (2.0 * (PI / 180.0)) &&
      abs(target_Wz) > abs(target_Vx) && 
      abs(target_Wz) > abs(target_Vy)) currentState = TURNING;
    else if (abs(target_Vx) > abs(target_Vy)) currentState = STRAFE;
    else currentState = FORWARD_BACK;
  }

  float ACCEL_STEP = 4.0;
  auto rampSpeed = [](float current, float target, float step) {
      if (current < target) return min(current + step, target);
      if (current > target) return max(current - step, target);
      return target;
  };

  current_Vx = rampSpeed(current_Vx, target_Vx, ACCEL_STEP);
  current_Vy = rampSpeed(current_Vy, target_Vy, ACCEL_STEP);
  current_Wz = rampSpeed(current_Wz, target_Wz, ACCEL_STEP);

  Vx = current_Vx; 
  Vy = current_Vy; 
  Wz = current_Wz;
}

/* =========================================================
   ================= KINEMATICS & MOTOR PID ================
   ========================================================= */
void mecanumControl() {
  float vx = Vx / 100.0;
  float vy = Vy / 100.0;
  float wz = Wz / 100.0;
  float A = L + W;
  w1 = (vy + vx - A*wz); 
  w2 = (vy - vx + A*wz);
  w3 = (vy + vx + A*wz);  
  w4 = (vy - vx - A*wz);
  float maxVal = max(max(abs(w1), abs(w2)), max(abs(w3), abs(w4)));
  if (maxVal > 1.0) { w1 /= maxVal; w2 /= maxVal;
  w3 /= maxVal; w4 /= maxVal; }
  w1 *= MAX_RPM; w2 *= MAX_RPM; w3 *= MAX_RPM; w4 *= MAX_RPM;
}

void pidCalculation() {
  float dt = INTERVAL / 1000.0;
  
  // Added Kp, Ki, and Kd as parameters to the calculation
  auto calc = [&](float target, float current, float &prevErr, float &integral, float &pwmOut, float kp, float ki, float kd) {
    if (target == 0) { 
        pwmOut = 0; 
        integral = 0; 
        prevErr = 0; 
        return; 
    }
    
    float err = target - current;
    integral += err * dt;
    // Cap the integral windup limit
    integral = constrain(integral, -1200, 1200); 
    
    float derivative = (err - prevErr) / dt;
    
    // Apply the specific PID constants passed into the function
    pwmOut = target + (kp * err) + (ki * integral) + (kd * derivative);
    prevErr = err;
    pwmOut = constrain(pwmOut, -MAX_RPM, MAX_RPM);
  };

  // Calculate using individual PID values for each wheel
  calc(w1, rpmM1, prevErr1, integral1, outRpm1, Kp1, Ki1, Kd1);
  calc(w2, rpmM2, prevErr2, integral2, outRpm2, Kp2, Ki2, Kd2);
  calc(w3, rpmM3, prevErr3, integral3, outRpm3, Kp3, Ki3, Kd3); 
  calc(w4, rpmM4, prevErr4, integral4, outRpm4, Kp4, Ki4, Kd4);
}

int rpmToPWM(float rpm) { 
  if (abs(rpm) < 1.0) return 0; 
  int pwm = (abs(rpm) * MAX_PWM) / MAX_RPM;
  int MIN_FRICTION_PWM = 150; 
  if (pwm > 0 && pwm < MIN_FRICTION_PWM) pwm = MIN_FRICTION_PWM;
  return constrain(pwm, 0, MAX_PWM);
}

void driveMotor(uint8_t chA, uint8_t chB, float rpm) {
  int pwm = rpmToPWM(rpm);
  if (rpm > 0)      { pca40.setPWM(chA, 0, pwm); pca40.setPWM(chB, 0, 0);
  } 
  else if (rpm < 0) { pca40.setPWM(chA, 0, 0);   pca40.setPWM(chB, 0, pwm);
  } 
  else              { pca40.setPWM(chA, 0, 0);   pca40.setPWM(chB, 0, 0); }
}

void outputMotors() {
  if (eStopActive) {
    driveMotor(M1A, M1B, 0); driveMotor(M2A, M2B, 0);
    driveMotor(M3A, M3B, 0); driveMotor(M4A, M4B, 0);
    return;
  }
  driveMotor(M1A, M1B, outRpm1); 
  driveMotor(M2A, M2B, outRpm2); 
  driveMotor(M3A, M3B, outRpm3);
  driveMotor(M4A, M4B, outRpm4); 
}

/* =========================================================
   ================= MACRO TEMPLATE M ======================
   ========================================================= */
void updateMacroM() {
  if (!runningMacroM) return;
  switch (macroStep) {
    case 1: 
      Serial.println("[MACRO-1] Lowering Arm...");
      startRelativeMove(0, 0, 0);
      moveServo(PIN_ARM_SPEAR, armDown);
      macroTimer = millis();
      macroStep = 2;
      break;

 case 2:
    // Beri jeda waktu fisik (misal: 600ms) agar lengan benar-benar turun
    if (millis() - macroTimer > 600) {
    Serial.println("[MACRO-2] Moving Left 0.70m & Back 1.20m...");
    startRelativeMove(-0.70, -1.20, 0.0);
    macroStep = 3;
    }
    break; 
    case 3:
      if (currentState == IDLE) {
        Serial.println("[MACRO-3] Moving Back 20cm...");
        startRelativeMove(-.20, 0.0, 0.0);
        macroStep = 4;
        return;
      }
      break;
    case 4:
      if (currentState == IDLE) {
        Serial.println("[MACRO-4] Moving Left 3cm...");
        startRelativeMove(0.0, -0.03, 0.0);
        macroStep = 5;
        return;
      }
      break;
    case 5: 
      if (currentState == IDLE) {
        Serial.println("[MACRO-5] Arrived! Closing Gripper...");
        startRelativeMove(0.0, 0.0, 0);  
        moveServo(PIN_GRIP, gripClose);
        macroTimer = millis(); 
        macroStep = 6;
      }
      break;
    case 6: 
      if (millis() - macroTimer > 500) { 
        Serial.println("[MACRO-6] Raising Arm Up...");
        startRelativeMove(0, 0, 0);
        moveServo(PIN_ARM_SPEAR, armUp);
        macroTimer = millis();
        macroStep = 7;
      }
      break;
    case 7: 
      if (millis() - macroTimer > 600) {
        Serial.println("[MACRO-7] Moving Forward 0.5m...");
        startRelativeMove(0.5, 0.0, 0.0); 
        macroStep = 8;
      }
      break;
    case 8: 
      if (currentState == IDLE) {
        if (macroTimer == 0){ macroTimer = millis();}
        else if (millis() - macroTimer > 1000) { 
          Serial.println("[MACRO-8] Forward complete. Rotating 180 Degrees...");
          startRelativeMove(0.0, 0.0, 180.0 * (PI / 180.0));
          macroStep = 9;
        }
      } else {
        macroTimer = 0;
      }
      break;

    case 9: 
      if (currentState == IDLE) {
        Serial.println("[MACRO] ALL SEQUENCES COMPLETED SUCCESSFULLY!");
        triggerBuzzer(300); 
        runningMacroM = false; 
        macroStep = 0;
      }
      break;
  }
}


// --- Add this to your global definitions/constants ---
// Adjust the multiplier if your library counts 1x or 2x instead of 4x quadrature
const float M7_TICKS_PER_DEGREE = (7.0f * 4.0f * 19.2f) / 360.0f; // ~1.4933

void setM7TargetAngle(float degrees) {
  m7TargetPos = (long)(degrees * M7_TICKS_PER_DEGREE);
  m7HoldActive = true;
}

// --- NON-BLOCKING AUTOMATIC SEQUENCES ENGINE ---
void updateArmSequenceStateMachine() {
  if (activeArmState ==ARM_IDLE) return;
  unsigned long now = millis();

  switch (activeArmState) {
    // ==========================================
    // SEQUENCE 1: Grab Put Up
    // ==========================================
    case STATE_S1_START:
      Serial.println("[Seq 1] 1/5: Turun ambil M5 (M5 CCW 250ms)");
      armStateTimer = now;
      runMotorCCW(M5A, M5B);
      activeArmState = STATE_S1_M5_TURUN;
      break;

    case STATE_S1_M5_TURUN:
      if (!isArmDelayPhase) {
        if (now - armStateTimer >= 200) {
          stopMotor(M5A, M5B);
          isArmDelayPhase = true; armDelayTimer = now;
        }
      } else if (now - armDelayTimer >= POST_MOVE_DELAY) {
        isArmDelayPhase = false;
        Serial.println("[Seq 1] 2/5: M5 Settled. Moving Asme to 45");
        moveAsmeServoNonBlocking(45); 
        activeArmState = STATE_S1_ASME_45;
      }
      break;

    case STATE_S1_ASME_45:
      if (!isArmDelayPhase) {
        if (!isServoMoving) {
          isArmDelayPhase = true; armDelayTimer = now;
        }
      } else if (now - armDelayTimer >= POST_MOVE_DELAY) {
        isArmDelayPhase = false;
        Serial.println("[Seq 1] 3/5: Asme Settled. Tutup M6 (M6 CW 650ms)");
        armStateTimer = now;
        runMotorCW(M6A, M6B); 
        activeArmState = STATE_S1_M6_TUTUP;
      }
      break;

    case STATE_S1_M6_TUTUP:
      if (!isArmDelayPhase) {
        if (now - armStateTimer >= 650) {
          stopMotor(M6A, M6B);
          isArmDelayPhase = true; armDelayTimer = now;
        }
      } else if (now - armDelayTimer >= POST_MOVE_DELAY) {
        isArmDelayPhase = false;
        Serial.println("[Seq 1] 4/5: M6 Settled. Moving M5 NAIK");
        armStateTimer = now;
        // runMotorCW(M5A, M5B);
        activeArmState = STATE_S1_M5_NAIK;
      }
      break;

    case STATE_S1_M5_NAIK:
      if (!isArmDelayPhase) {
        if (now - armStateTimer >= 210) {
          stopMotor(M5A, M5B);
          isArmDelayPhase = true; armDelayTimer = now;
        }
      } else if (now - armDelayTimer >= POST_MOVE_DELAY) {
        isArmDelayPhase = false;
        Serial.println("[Seq 1] M5 Settled. Moving ASME to 210");
        moveAsmeServoNonBlocking(210);
        activeArmState = STATE_S1_ASME_208; 
      }
      break;

    case STATE_S1_ASME_208:
      if (!isArmDelayPhase) {
        if (!isServoMoving) {
          isArmDelayPhase = true; armDelayTimer = now;
        }
      } else if (now - armDelayTimer >= POST_MOVE_DELAY) {
        isArmDelayPhase = false;
        Serial.println("[Seq 1] 5/5: Asme Settled. Buka M6 (M6 CCW 411ms)");
        armStateTimer = now;
        runMotorCCW(M6A, M6B);
        activeArmState = STATE_S1_M6_BUKA;
      }
      break;

    case STATE_S1_M6_BUKA:
      if (!isArmDelayPhase) {
        if (now - armStateTimer >= 411) {
          stopMotor(M6A, M6B);
          isArmDelayPhase = true; armDelayTimer = now;
        }
      } else if (now - armDelayTimer >= POST_MOVE_DELAY) {
        isArmDelayPhase = false;
        Serial.println("[Seq 1] COMPLETE."); 
        activeArmState = ARM_IDLE; 
      }
      break;

    // ==========================================
    // SEQUENCE 2: Arm Down Without Box
    // ==========================================
    case STATE_S2_START:
      Serial.println("[Seq 2] 1/2: Moving Asme to 0");
      moveAsmeServoNonBlocking(28);
      activeArmState = STATE_S2_ASME_0;
      break;

    case STATE_S2_ASME_0:
      if (!isArmDelayPhase) {
        if (!isServoMoving) {
          isArmDelayPhase = true; armDelayTimer = now;
        }
      } else if (now - armDelayTimer >= POST_MOVE_DELAY) {
        isArmDelayPhase = false;
        Serial.println("[Seq 2] 2/2: Asme Settled. Naik lepas M5 (M5 CW 185ms)");
        armStateTimer = now;
        runMotorCW(M5A, M5B);
        activeArmState = STATE_S2_M5_NAIK;
      }
      break;

    case STATE_S2_M5_NAIK:
      if (!isArmDelayPhase) {
        if (now - armStateTimer >= 185) {
          stopMotor(M5A, M5B);
          isArmDelayPhase = true; armDelayTimer = now;
        }
      } else if (now - armDelayTimer >= POST_MOVE_DELAY) {
        isArmDelayPhase = false;
        Serial.println("[Seq 2] COMPLETE.");
        activeArmState = ARM_IDLE; 
      }
      break;

    // ==========================================
    // SEQUENCE 3: Grab Box on Robot
    // ==========================================
    case STATE_S3_START:
      Serial.println("[Seq 3] 1/5: Moving Asme to 220");
      moveAsmeServoNonBlocking(220);
      activeArmState = STATE_S3_ASME_208;
      break;

    case STATE_S3_ASME_208:
      if (!isArmDelayPhase) {
        if (!isServoMoving) {
          isArmDelayPhase = true; armDelayTimer = now;
        }
      } else if (now - armDelayTimer >= POST_MOVE_DELAY) {
        isArmDelayPhase = false;
        Serial.println("[Seq 3] 2/5: Asme Settled. Turun ambil M5 (M5 CCW 200ms)");
        armStateTimer = now;
        runMotorCCW(M5A, M5B);
        activeArmState = STATE_S3_M5_TURUN;
      }
      break;

    case STATE_S3_M5_TURUN:
      if (!isArmDelayPhase) {
        if (now - armStateTimer >= 200) {
          stopMotor(M5A, M5B);
          isArmDelayPhase = true; armDelayTimer = now;
        }
      } else if (now - armDelayTimer >= POST_MOVE_DELAY) {
        isArmDelayPhase = false;
        Serial.println("[Seq 3] 3/5: M5 Settled. Tutup M6 (M6 CW 650ms)");
        armStateTimer = now;
        runMotorCW(M6A, M6B);
        activeArmState = STATE_S3_M6_TUTUP;
      }
      break;

    case STATE_S3_M6_TUTUP:
      if (!isArmDelayPhase) {
        if (now - armStateTimer >= 650) {
          stopMotor(M6A, M6B);
          isArmDelayPhase = true; armDelayTimer = now;
        }
      } else if (now - armDelayTimer >= POST_MOVE_DELAY) {
        isArmDelayPhase = false;
        Serial.println("[Seq 3] 4/5: M6 Settled. Moving Asme to 180");
        moveAsmeServoNonBlocking(200);
        activeArmState = STATE_S3_ASME_180;
      }
      break;

    case STATE_S3_ASME_180:
      if (!isArmDelayPhase) {
        if (!isServoMoving) {
          isArmDelayPhase = true; armDelayTimer = now;
        }
      } else if (now - armDelayTimer >= POST_MOVE_DELAY) {
        isArmDelayPhase = false;
        Serial.println("[Seq 3] 5/5: Asme Settled. M5 CCW for 810ms");
        armStateTimer = now;
        runMotorCCW(M5A, M5B);
        activeArmState = STATE_S3_M5_CCW_LONG;
      }
      break;

    case STATE_S3_M5_CCW_LONG:
      if (!isArmDelayPhase) {
        if (now - armStateTimer >= 1250) {
          stopMotor(M5A, M5B);
          isArmDelayPhase = true; armDelayTimer = now;
        }
      } else if (now - armDelayTimer >= POST_MOVE_DELAY) {
        isArmDelayPhase = false;
        Serial.println("[Seq 3] COMPLETE."); 
        activeArmState = ARM_IDLE; 
      }
      break;

    // ==========================================
    // SEQUENCE 4: Place Box from up
    // ==========================================
    case STATE_S4_START:
      Serial.println("[Seq 4] 1/2: Buka M6 (M6 CCW 411ms)");
      armStateTimer = now;
      runMotorCCW(M6A, M6B);
      activeArmState = STATE_S4_M6_BUKA;
      break;

    case STATE_S4_M6_BUKA:
      if (!isArmDelayPhase) {
        if (now - armStateTimer >= 411) {
          stopMotor(M6A, M6B);
          isArmDelayPhase = true; armDelayTimer = now;
        }
      } else if (now - armDelayTimer >= POST_MOVE_DELAY) {
        isArmDelayPhase = false;
        Serial.println("[Seq 4] 2/2: M6 Settled. M5 CW for 1800ms");
        armStateTimer = now;
        runMotorCW(M5A, M5B);
        activeArmState = STATE_S4_M5_CW_LONG;
      }
      break;

    case STATE_S4_M5_CW_LONG:
      if (!isArmDelayPhase) {
        if (now - armStateTimer >= 1220) {
          stopMotor(M5A, M5B);
          isArmDelayPhase = true; armDelayTimer = now;
        }
      } else if (now - armDelayTimer >= POST_MOVE_DELAY) {
        isArmDelayPhase = false;
        Serial.println("[Seq 4] COMPLETE.");
        activeArmState = ARM_IDLE;
      }
      break;

    // ==========================================
    // SEQUENCE 5: Grab Box Only
    // ==========================================
    case STATE_S5_START:
      Serial.println("[Seq 5] 1/5: Turun ambil M5 (M5 CCW 200ms)");
      armStateTimer = now;
      runMotorCCW(M5A, M5B);
      activeArmState = STATE_S5_M5_TURUN;
      break;

    case STATE_S5_M5_TURUN:
      if (!isArmDelayPhase) {
        if (now - armStateTimer >= 200) {
          stopMotor(M5A, M5B);
          isArmDelayPhase = true; armDelayTimer = now;
        }
      } else if (now - armDelayTimer >= POST_MOVE_DELAY) {
        isArmDelayPhase = false;
        Serial.println("[Seq 5] 2/5: M5 Settled. Moving Asme to 45");
        moveAsmeServoNonBlocking(45);
        activeArmState = STATE_S5_ASME_45;
      }
      break;

    case STATE_S5_ASME_45:
      if (!isArmDelayPhase) {
        if (!isServoMoving) {
          isArmDelayPhase = true; armDelayTimer = now;
        }
      } else if (now - armDelayTimer >= POST_MOVE_DELAY) {
        isArmDelayPhase = false;
        Serial.println("[Seq 5] 3/5: Asme Settled. Tutup M6 (M6 CW 650ms)");
        armStateTimer = now;
        runMotorCW(M6A, M6B);
        activeArmState = STATE_S5_M6_TUTUP;
      }
      break;

    case STATE_S5_M6_TUTUP:
      if (!isArmDelayPhase) {
        if (now - armStateTimer >= 650) {
          stopMotor(M6A, M6B);
          isArmDelayPhase = true; armDelayTimer = now;
        }
      } else if (now - armDelayTimer >= POST_MOVE_DELAY) {
        isArmDelayPhase = false;
        Serial.println("[Seq 5] 4/5: M6 Settled. Naik lepas M5 (M5 CW 185ms)");
        armStateTimer = now;
        runMotorCW(M5A, M5B);
        activeArmState = STATE_S5_M5_NAIK;
      }
      break;

    case STATE_S5_M5_NAIK:
      if (!isArmDelayPhase) {
        if (now - armStateTimer >= 185) {
          stopMotor(M5A, M5B);
          isArmDelayPhase = true; armDelayTimer = now;
        }
      } else if (now - armDelayTimer >= POST_MOVE_DELAY) {
        isArmDelayPhase = false;
        Serial.println("[Seq 5] 5/5: M5 Settled. Moving Asme to 0");
        moveAsmeServoNonBlocking(28);
        activeArmState = STATE_S5_ASME_0;
      }
      break;
      
    case STATE_S5_ASME_0:
      if (!isArmDelayPhase) {
        if (!isServoMoving) {
          isArmDelayPhase = true; armDelayTimer = now;
        }
      } else if (now - armDelayTimer >= POST_MOVE_DELAY) {
        isArmDelayPhase = false;
        Serial.println("[Seq 5] COMPLETE.");
        activeArmState = ARM_IDLE;
      }
      break;

    // ==========================================
    // SEQUENCE 6: Prepare Box From Down
    // ==========================================
    case STATE_S6_START:
      Serial.println("[Seq 6] 1/3: Moving Asme to 150");
      moveAsmeServoNonBlocking(150);
      activeArmState = STATE_S6_ASME_150;
      break;

    case STATE_S6_ASME_150:
      if (!isArmDelayPhase) {
        if (!isServoMoving) {
          isArmDelayPhase = true; armDelayTimer = now;
        }
      } else if (now - armDelayTimer >= POST_MOVE_DELAY) {
        isArmDelayPhase = false;
        Serial.println("[Seq 6] 2/3: Asme Settled. M5 CCW for 1860ms");
        armStateTimer = now;
        runMotorCCW(M5A, M5B);
        activeArmState = STATE_S6_M5_CCW_LONG;
      }
      break;

    case STATE_S6_M5_CCW_LONG:
      if (!isArmDelayPhase) {
        if (now - armStateTimer >= 850) {
          stopMotor(M5A, M5B);
          isArmDelayPhase = true; armDelayTimer = now;
        }
      } else if (now - armDelayTimer >= POST_MOVE_DELAY) {
        isArmDelayPhase = false;
        Serial.println("[Seq 6] 3/3: M5 Settled. Moving Asme to 215");
        moveAsmeServoNonBlocking(215);
        activeArmState = STATE_S6_ASME_215;
      }
      break;

    case STATE_S6_ASME_215:
      if (!isArmDelayPhase) {
        if (!isServoMoving) {
          isArmDelayPhase = true; armDelayTimer = now;
        }
      } else if (now - armDelayTimer >= POST_MOVE_DELAY) {
        isArmDelayPhase = false;
        Serial.println("[Seq 6] COMPLETE.");
        activeArmState = ARM_IDLE;
      }
      break;

    default: activeArmState = ARM_IDLE; break;
  }
}

void moveAsmeServoNonBlocking(int targetAngle, int speedOverride) {
  targetAngle = constrain(targetAngle, 0, SOFTWARE_LIMIT_MAX);
  targetAsmeAngle = targetAngle;
  customStepDelay = speedOverride;
  
  currentPulse = map(currentAsmeAngle, 0, SERVO_PHYSICAL_MAX, SERVOMIN, SERVOMAX);
  targetPulse  = map(targetAsmeAngle, 0, SERVO_PHYSICAL_MAX, SERVOMIN, SERVOMAX);
  
  stepDir = (targetPulse > currentPulse) ? 1 : -1;
  isServoMoving = true; 
  
  // Instantly finish if already there
  if (currentPulse == targetPulse) {
    isServoMoving = false; 
  }
}

void updateAsmeServo() {
  if (!isServoMoving) return; 
  
  unsigned long currentTime = millis();
  int tempAngle = map(currentPulse, SERVOMIN, SERVOMAX, 0, SERVO_PHYSICAL_MAX);
  int stepDelay = (customStepDelay > 0) ? customStepDelay : ((stepDir == 1) ? 18 : ((tempAngle < 120) ? 15 : 12));

  if (currentTime - lastServoStepTime >= (unsigned long)stepDelay) {
    lastServoStepTime = currentTime;
    
    int stepSize = (stepDir == -1) ? 1 : 1; 
    if (targetAsmeAngle == 45) stepSize = 1;
    
    int currentJump = min((int)abs(targetPulse - currentPulse), stepSize);
    currentPulse += (stepDir * currentJump);
    pca60.setPWM(ASME_SERVO_PIN, 0, currentPulse);
    
    currentAsmeAngle = map(currentPulse, SERVOMIN, SERVOMAX, 0, SERVO_PHYSICAL_MAX);
    
    // Check if target is reached
    if (currentPulse == targetPulse) {
      currentAsmeAngle = targetAsmeAngle;
      isServoMoving = false; // Flag to tell state machine to start the delay
    }
  }
}


// --- UTILITIES & LEGEND ---
void printCommandMenu() {
  Serial.println("\n--- ROBOT MASTER INTEGRATED MENU ---");
  Serial.println("[j..o] Arm Sequence 1-6       | [M] Chassis Macro M  | [N] Chassis Macro N");
  Serial.println("[1] M5 CW   | [2] M5 CCW      | [0] M5 STOP (Lengan/Gripper)");
  Serial.println("[4] M6 CW   | [5] M6 CCW      | [3] M6 STOP (Motor Engsel)");
  Serial.println("[7] M6 CW   | [8] M6 CCW      | [6] M7 STOP (Motor Engsel bahu)");
  Serial.println("[G F S T]   : Trajektori Sasis| [V Pin Deg]: Standard Servo Drive");
  Serial.println("[P F B]     : Pneumatic State | [W 1/0]    : Deadwheel Toggle");
  Serial.println("[L M R G B] : Custom LED Strip | [S] EMERGENCY STOP  | [Z] SYSTEM RESET");
  Serial.println("------------------------------------\n");
}

void runMotorCW(uint8_t pinA, uint8_t pinB) {
  if (pinA == 13){
    pca60.setPWM(pinA, 0, 3482); pca60.setPWM(pinB, 0, 0);
    return;
  }
  pca60.setPWM(pinA, 0, 3482); pca60.setPWM(pinB, 0, 0);
}
void runMotorCCW(uint8_t pinA, uint8_t pinB) {
  if (pinA == 13){
    pca60.setPWM(pinA, 0, 0); pca60.setPWM(pinB, 0, 3482);
    return;
  }
  pca60.setPWM(pinA, 0, 0); pca60.setPWM(pinB, 0, 3482);
}
void stopMotor(uint8_t pinA, uint8_t pinB) {
  pca60.setPWM(pinA, 0, 0); pca60.setPWM(pinB, 0, 0);
}
void brakeMotor(uint8_t pinA, uint8_t pinB){
  pca60.setPWM(pinA, 0, 300); pca60.setPWM(pinB, 0, 0);
}

struct LiftMechanism {
  String name;
  uint8_t pwmPinA;
  uint8_t pwmPinB;
  uint8_t pneumaticPin;
  Encoder* encoder;
  
  // Instance-specific properties for handling weight variance
  int liftMaxPWM;
  int retractMaxPWM;
  int gravityBasePWM;
  long liftTarget;
  long retractTarget;

  SystemState state = STATE_IDLE;
  unsigned long timerStart = 0;
  unsigned long sequenceTimer = 0;
  long targetPosition = 0;
  int activeHoldingPWM = 0; 

  void init() {
    pinMode(pneumaticPin, OUTPUT);
    digitalWrite(pneumaticPin, LOW);
  }

  void setMotorSpeed(int speed) {
    speed = constrain(speed, -liftMaxPWM, liftMaxPWM);
    if (speed > 0) {
      pca40.setPWM(pwmPinA, 0, speed);
      pca40.setPWM(pwmPinB, 0, 0);
    } else if (speed < 0) {
      pca40.setPWM(pwmPinA, 0, 0);
      pca40.setPWM(pwmPinB, 0, abs(speed));
    } else {
      pca40.setPWM(pwmPinA, 0, 0);
      pca40.setPWM(pwmPinB, 0, 0);
    }
  }

  void setPneumatic(bool active) {
    digitalWrite(pneumaticPin, active ? HIGH : LOW);
  }

  // --- UNIFIED POSITION LOGIC ---
  void prepareTarget(long target) {
    targetPosition = target;
    if (target >= encoder->read()) {
      activeHoldingPWM = gravityBasePWM;  
    } else {
      activeHoldingPWM = -gravityBasePWM; 
    }
  }

  bool runPositionController() {
    long error = targetPosition - encoder->read();
    int tolerance = 20; 

    if (error > tolerance) {
      setMotorSpeed(liftMaxPWM); 
      return false;
    } 
    else if (error < -tolerance) {
      setMotorSpeed(-retractMaxPWM); 
      return false;
    } 
    else {
      setMotorSpeed(activeHoldingPWM); 
      return true; 
    }
  }

  // --- MANUAL TARGET CONTROL ---
  void setTargetPosition(long target) {
    timerStart = millis();
    prepareTarget(target); 
    state = STATE_MANUAL_POS;
    Serial.print(name); 
    Serial.print(" moving to RAW POS target: "); 
    Serial.println(target);
  }

  void startManual(int speed) {
    encoder->write(0);
    timerStart = millis();
    state = STATE_MANUAL;
    setMotorSpeed(speed);
    Serial.print(name); Serial.println(" Motor Activated. Timer and Encoder reset.");
  }

  void stopManual() {
    setMotorSpeed(0);
    state = STATE_IDLE;
    unsigned long elapsed = millis() - timerStart;
    long currentEnc = encoder->read();
    Serial.print(name); Serial.print(" Motor Deactivated. Time(ms): ");
    Serial.print(elapsed);
    Serial.print(" | Enc Count: ");
    Serial.println(currentEnc);
  }

  // --- ENCODER SEQUENCE MODES ---
  void triggerLiftSequence() {
    encoder->write(0);
    prepareTarget(liftTarget); // Uses instance-specific target
    state = STATE_SEQ_LIFT_MOVING;
    setPneumatic(false);
    Serial.print(name); Serial.print(" Starting Encoder Lift Sequence to "); Serial.println(liftTarget);
  }

  void triggerRetractSequence() {
    setPneumatic(false); 
    sequenceTimer = millis();
    state = STATE_SEQ_RETRACT_WAIT_PNEUMATIC;
    Serial.print(name); Serial.println(" Starting Encoder Retract Sequence. Waiting for pneumatic...");
  }

  // --- TIME SEQUENCE MODES ---
  void triggerTimeLiftSequence() {
    sequenceTimer = millis();
    state = STATE_SEQ_TIME_LIFT_MOVING;
    setPneumatic(false);
    Serial.print(name); Serial.println(" Starting Time-Based Lift Sequence (1300ms)...");
  }

  void triggerTimeRetractSequence() {
    setPneumatic(false);
    sequenceTimer = millis();
    state = STATE_SEQ_TIME_RETRACT_WAIT_PNEUMATIC;
    Serial.print(name); Serial.println(" Starting Time-Based Retract Sequence. Waiting for pneumatic...");
  }

  void update() {
    switch (state) {
      case STATE_IDLE:
      case STATE_MANUAL:
        break;

      case STATE_MANUAL_POS: 
        runPositionController(); 
        break;

      // ================= LIFTING (ENCODER) =================
      case STATE_SEQ_LIFT_MOVING:
        if (runPositionController()) { 
          setPneumatic(true); 
          sequenceTimer = millis();
          state = STATE_SEQ_LIFT_HOLDING;
          Serial.print(name); Serial.println(" Lift target reached. Holding position & locking pneumatic.");
        }
        break;

      case STATE_SEQ_LIFT_HOLDING:
        setMotorSpeed(activeHoldingPWM); 
        if (millis() - sequenceTimer >= PNEUMATIC_DELAY) {
          setMotorSpeed(0); 
          state = STATE_IDLE;
          Serial.print(name); Serial.println(" Pneumatic locked safely. Motor deactivated.");
        }
        break;

      // ================= RETRACTING (ENCODER) =================
      case STATE_SEQ_RETRACT_WAIT_PNEUMATIC:
        if ((millis() - sequenceTimer >= PNEUMATIC_DELAY) && runPositionController()) {
          prepareTarget(retractTarget); // Uses instance-specific target
          state = STATE_SEQ_RETRACT_MOVING;
          Serial.print(name); Serial.print(" Pneumatic retracted. Lowering to target "); Serial.println(retractTarget);
        }
        break;

      case STATE_SEQ_RETRACT_MOVING:
        if (runPositionController()) {
          sequenceTimer = millis();
          state = STATE_SEQ_RETRACT_HOLDING;
          Serial.print(name); Serial.println(" Retract target reached. Holding briefly.");
        }
        break;

      case STATE_SEQ_RETRACT_HOLDING:
        setMotorSpeed(activeHoldingPWM); 
        if (millis() - sequenceTimer >= PNEUMATIC_DELAY) {
          setMotorSpeed(0);
          state = STATE_IDLE;
          Serial.print(name); Serial.println(" Retract complete. Motor deactivated.");
        }
        break;

      // ================= LIFTING (TIME) =================
      case STATE_SEQ_TIME_LIFT_MOVING:
        setMotorSpeed(liftMaxPWM); 
        if (millis() - sequenceTimer >= TIME_SEQUENCE_DURATION) {
          setPneumatic(true); 
          sequenceTimer = millis();
          state = STATE_SEQ_TIME_LIFT_HOLDING; 
          Serial.print(name); Serial.println(" 1300ms Lift time reached. Firing pneumatic & holding steady.");
        }
        break;

      case STATE_SEQ_TIME_LIFT_HOLDING:
        setMotorSpeed(gravityBasePWM); 
        if (millis() - sequenceTimer >= PNEUMATIC_DELAY) {
          setMotorSpeed(0); 
          state = STATE_IDLE;
          Serial.print(name); Serial.println(" Pneumatic locked safely. Motor deactivated.");
        }
        break;

      // ================= RETRACTING (TIME) =================
      case STATE_SEQ_TIME_RETRACT_WAIT_PNEUMATIC:
        if (millis() - sequenceTimer >= PNEUMATIC_DELAY) {
          sequenceTimer = millis();
          state = STATE_SEQ_TIME_RETRACT_MOVING;
          Serial.println(" Pneumatic retracted. Lowering for 1300ms...");
        }
        break;

      case STATE_SEQ_TIME_RETRACT_MOVING:
        setMotorSpeed(-liftMaxPWM); 
        if (millis() - sequenceTimer >= TIME_SEQUENCE_DURATION) {
          sequenceTimer = millis();
          state = STATE_SEQ_TIME_RETRACT_HOLDING; 
          Serial.print(name); Serial.println(" 1300ms Retract time reached. Waiting briefly.");
        }
        break;

      case STATE_SEQ_TIME_RETRACT_HOLDING:
        setMotorSpeed(-gravityBasePWM); 
        if (millis() - sequenceTimer >= PNEUMATIC_DELAY) {
          setMotorSpeed(0);
          state = STATE_IDLE;
          Serial.print(name); Serial.println(" Retract complete. Motor deactivated.");
        }
        break;
    }
  }
};

// ==============================================================================
// Instantiate Mechanisms with Specific Targets & Weights
// ==============================================================================
// Structure initialization matches: { Name, PinA, PinB, PneumaticPin, EncoderObj, HoldPWM, LiftTarget, RetractTarget }
LiftMechanism frontLift = {
  "FRONT", M8A, M8B, FRONT_PNEUMATIC_PIN, &encFront,
  2400, // Lift max pwm 
  1600, // retract Max pwm
  600,  // Increased Hold PWM to counter weight/slip
  2350, // Specific Front target count
  0     // Front retract target
};

LiftMechanism backLift  = {
  "BACK",  M9A, M9B, BACK_PNEUMATIC_PIN,  &encBack,  
  2000, // Lift max pwm
  1800, //retract max pwm
  250,  // Hold PWM
  2350, // Specific Back target count
  0     // Back retract target
};


/* =========================================================
   ================= MACRO TEMPLATE N ======================
   ========================================================= */
void updateMacroN() {
  if (!runningMacroN) return;
  switch (macroStepN) {
    case 1: 
      Serial.println("[MACRO-N-1] Extending BOTH pneumatics (HIGH)...");
      frontLift.triggerLiftSequence();
      backLift.triggerLiftSequence();
      USE_DEADWHEELS = false; 
      macroTimerN = millis();
      macroStepN = 2;
      break;
    case 2:
      if (millis() - macroTimerN >= 1600) {
        Serial.println("[MACRO-N-2] Pneu Extend complete. Moving Forward 45cm...");
        startRelativeMove(0.45, 0.0, 0.0);
        macroStepN = 3;
      }
      break;
    case 3:
      if (currentState == IDLE) {
        Serial.println("[MACRO-N-3] Arrived. Retracting FRONT pneumatic (LOW)...");
        frontLift.triggerRetractSequence();
        macroTimerN = millis(); 
        macroStepN = 4;
      }
      break;
    case 4:
      if (millis() - macroTimerN >= 5000) {
        Serial.println("[MACRO-N-4] Front Pneu Retract complete. Moving Forward 47cm...");
        startRelativeMove(0.44, 0.0, 0.0);
        macroStepN = 5;
      }
      break;
    case 5:
      if (currentState == IDLE) {
        Serial.println("[MACRO-N-5] Arrived. Retracting BACK pneumatic (LOW)...");
        backLift.triggerRetractSequence();
        macroTimerN = millis(); 
        macroStepN = 6;
      }
      break;
    case 6:
      if (millis() - macroTimerN >= 5000) {
        Serial.println("[MACRO-N-6] Back Pneu Retract complete. Moving Forward 17cm...");
        startRelativeMove(0.20, 0.0, 0.0);
        macroStepN = 7;
      }
      break;
    case 7:
      if (currentState == IDLE) {
        Serial.println("[MACRO-N] SEQUENCE COMPLETED SUCCESSFULLY!");
        triggerBuzzer(300); 
        runningMacroN = false; 
        USE_DEADWHEELS = true;   // ADD
        macroStepN = 0;
      }
      break;
  }
}
/* =========================================================
   ================= COMMAND PARSER & DEBUG ================
   ========================================================= */
void readInput() {
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    line.trim();
    if(line.length() < 1) return;

    String lineUpper = line;
    lineUpper.toUpperCase();

    if (lineUpper == "FRONT SEQ LIFT") { frontLift.triggerLiftSequence(); return; }
    if (lineUpper == "BACK SEQ LIFT") { backLift.triggerLiftSequence(); return; }
    if (lineUpper == "FRONT SEQ RETRACT") { frontLift.triggerRetractSequence(); return; }
    if (lineUpper == "BACK SEQ RETRACT") { backLift.triggerRetractSequence(); return; }
    
    if (lineUpper == "FRONT SEQ TIME LIFT") { frontLift.triggerTimeLiftSequence(); return; }
    if (lineUpper == "BACK SEQ TIME LIFT") { backLift.triggerTimeLiftSequence(); return; }
    if (lineUpper == "FRONT SEQ TIME RETRACT") { frontLift.triggerTimeRetractSequence(); return; }
    if (lineUpper == "BACK SEQ TIME RETRACT") { backLift.triggerTimeRetractSequence(); return; }

    if (lineUpper == "SEQ LIFT") { frontLift.triggerLiftSequence(); backLift.triggerLiftSequence(); return; }
    if (lineUpper == "SEQ RETRACT") { frontLift.triggerRetractSequence(); backLift.triggerRetractSequence(); return; }
    if (lineUpper == "SEQ TIME LIFT") { frontLift.triggerTimeLiftSequence(); backLift.triggerTimeLiftSequence(); return; }
    if (lineUpper == "SEQ TIME RETRACT") { frontLift.triggerTimeRetractSequence(); backLift.triggerTimeRetractSequence(); return; }

    char cmd = line.charAt(0);

    switch(cmd) {
      case 'j': if (activeArmState == ARM_IDLE) { activeArmState = STATE_S1_START; isArmDelayPhase = false; } break;
      case 'k': if (activeArmState == ARM_IDLE) { activeArmState = STATE_S2_START; isArmDelayPhase = false; } break;
      case 'l': if (activeArmState == ARM_IDLE) { activeArmState = STATE_S3_START; isArmDelayPhase = false; } break;
      case 'm': if (activeArmState == ARM_IDLE) { activeArmState = STATE_S4_START; isArmDelayPhase = false; } break;
      case 'n': if (activeArmState == ARM_IDLE) { activeArmState = STATE_S5_START; isArmDelayPhase = false; } break;
      case 'o': if (activeArmState == ARM_IDLE) { activeArmState = STATE_S6_START; isArmDelayPhase = false; } break;
      
      case '1': 
        runMotorCW(M5A, M5B);
        if (!m5ManualRunning) { m5ManualStart = millis(); m5ManualRunning = true; Serial.println("M5 CW Start");
        }
        break; 
      case '2': 
        runMotorCCW(M5A, M5B);
        if (!m5ManualRunning) { m5ManualStart = millis(); m5ManualRunning = true; Serial.println("M5 CCW Start");
        }
        break; 
      case '0': 
        stopMotor(M5A, M5B);
        if (m5ManualRunning) {
          Serial.print("M5 Stop. Duration: "); Serial.print(millis() - m5ManualStart);
          Serial.println(" ms");
          m5ManualRunning = false;
        }
        break;

      case '4': 
        runMotorCW(M6A, M6B);
        if (!m6ManualRunning) { m6ManualStart = millis(); m6ManualRunning = true; Serial.println("M6 CW Start");
        }
        break; 
      case '5': 
        runMotorCCW(M6A, M6B);
        if (!m6ManualRunning) { m6ManualStart = millis(); m6ManualRunning = true; Serial.println("M6 CCW Start");
        }
        break; 
      case '3': 
        stopMotor(M6A, M6B);
        if (m6ManualRunning) {
          Serial.print("M6 Stop. Duration: "); Serial.print(millis() - m6ManualStart);
          Serial.println(" ms");
          m6ManualRunning = false;
        }
        break;

      case '?':
        printCommandMenu();
        break;

      case 'M': 
        if(!eStopActive && !runningMacroM && !runningMacroN) {
          runningMacroM = true;
          macroStep = 1; macroTimer = 0; 
          Serial.println("[MACRO] STARTING TEMPLATE M...");
          triggerBuzzer(150);
        }
        break;
      case 'N': 
        if(!eStopActive && !runningMacroN && !runningMacroM) {
          runningMacroN = true;
          macroStepN = 1; macroTimerN = 0; 
          Serial.println("[MACRO] STARTING TEMPLATE N...");
          triggerBuzzer(150);
        }
        break;

      case 'G': { 
        float fwd_val = 0.0, strf_val = 0.0, turn_deg = 0.0;
        if (sscanf(line.c_str(), "G %f %f %f", &fwd_val, &strf_val, &turn_deg) == 3) {
          startRelativeMove(fwd_val, strf_val, turn_deg * (PI / 180.0));
          triggerBuzzer(50);
        } else {
          Serial.println("[ERROR] Format G salah! Gunakan: G <fwd> <strafe> <turn_deg>");
        }
        break;
      }

      case 'V': { 
        int pin = 0, angle = 0;
        if (sscanf(line.c_str(), "V %d %d", &pin, &angle) == 2) {
          if(pin == PIN_ARM_SPEAR || pin == PIN_GRIP)  moveServo(pin, angle);
          else if (pin == ASME_SERVO_PIN) moveAsmeServoNonBlocking(angle);
        } else {
          Serial.println("[ERROR] Format V salah! Gunakan: V <pin> <angle>");
        }
        break;
      }

      case 'H': {
        int frontCmd = 0, backCmd = 0;
        if (sscanf(line.c_str(), "H %d %d", &frontCmd, &backCmd) == 2) {
          if (frontCmd == 1) frontLift.startManual(LIFT_MAX_PWM);
          else if (frontCmd == 0) frontLift.stopManual();
          
          if (backCmd == 1) backLift.startManual(LIFT_MAX_PWM);
          else if (backCmd == 0) backLift.stopManual();

        }
        break;
      }

      // ---> UPDATED PNEUMATIC COMMAND (Merges with your existing P) <---
      case 'P': { 
        int frontState = 0, backState = 0;
        if (sscanf(line.c_str(), "P %d %d", &frontState, &backState) == 2) { 
          // 1. Set the pneumatic objects
          frontLift.setPneumatic(frontState == 1);
          backLift.setPneumatic(backState == 1);
          
        } else { 
          Serial.println("[ERROR] Format P salah! Gunakan: P <front> <back>"); 
        } 
        break;
      }

      case 'W': { 
        int dwState = 0;
        if (sscanf(line.c_str(), "W %d", &dwState) == 1) {
          USE_DEADWHEELS = (dwState == 1);
        }
        break;
      }

      case 'B': { 
        int duration = 0;
        if (sscanf(line.c_str(), "B %d", &duration) == 1) {
          triggerBuzzer(duration);
        }
        break;
      }

      case 'L': {
        int incomingMode = 0;
        int r_val = 0, g_val = 0, b_val = 0;
        if (sscanf(line.c_str(), "L %d %d %d %d", &incomingMode, &r_val, &g_val, &b_val) == 4) {
          customLedMode = incomingMode;
          customR = constrain(r_val, 0, 255);
          customG = constrain(g_val, 0, 255);
          customB = constrain(b_val, 0, 255);
        } else {
          Serial.println("[ERROR] Format L salah! Gunakan: L <mode> <r> <g> <b>");
        }
        break;
      }
      case 'K':{
        int m1a = 0, m1b = 0, m2a = 0, m2b = 0, m3a = 0, m3b = 0, m4a = 0, m4b = 0;
        if (sscanf(line.c_str(), "K %d %d %d %d %d %d %d %d", &m1a, &m1b, &m2a, &m2b, &m3a, &m3b, &m4a, &m4b) == 8){
        M1A = m1a;
        M1B = m1b;
        M2A = m2a;
        M2B = m2b;
        M3A = m3a;
        M3B = m3b;
        M4A = m4a;
        M4B = m4b;
        }else {
          Serial.println("[ERROR] Format K salah! Gunakan: K <m1a> <m1b> <m2a> <m2b> <m3a> <m3b> <m4a> <m4b>");
        }
      break;
      }
      
      
      case 'X': {
        int maxSpeed = 0;
        if (sscanf(line.c_str(), "X %d", &maxSpeed) == 1) {
          SPEED_LIMIT = constrain(maxSpeed, 20.0, 220.0);
        }else {
          Serial.println("[ERROR] Format X salah! Gunakan: X <speedLimit>");
        }
        break;
      }
      case 'S': 
          eStopActive = !eStopActive;
          runningMacroM = 0;
          runningMacroN = 0;
          frontLift.stopManual();   // ADD
          backLift.stopManual();    // ADD
          activeArmState = ARM_IDLE;
          customLedMode = 0;
          stopMotor(M5A, M5B);
          stopMotor(M6A, M6B);
          m7HoldActive = false;
          m7Running    = false;
          target_forward = acc_forward;
          target_strafe = acc_strafe;
          target_turn = acc_theta;
          triggerBuzzer(600);
          Serial.println("[CMD] EMERGENCY STOP");
          break;

      case 'Z':
          eStopActive = false;
          acc_forward = 0;
          acc_strafe = 0;
          acc_theta = 0;
          target_forward = 0;
          target_strafe = 0;
          target_turn = 0;

          odom_x = 0; odom_y = 0; odom_theta = 0;
          is_imu_offset_initialized = false;  // re-captures boot angle on next IMU packet
          imu_yaw_rad       = 0;
          prev_imu_yaw_rad  = 0;

          runningMacroM = false;
          runningMacroN = false;
          frontLift.stopManual();   // ADD
          backLift.stopManual();    // ADD
          activeArmState = ARM_IDLE;
          customLedMode = 0;
          stopMotor(M5A, M5B);
          stopMotor(M6A, M6B);
          m7HoldActive = false;
          m7Running    = false;
          triggerBuzzer(200);
          Serial.println("[CMD] SYSTEM RESET & ODOM ZEROED");
         
    }
  }
}
void printData() {
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint >= 200) {
    lastPrint = millis();

    // existing relative system
    Serial.printf("REL -> FWD:%.3f STRF:%.3f T:%.2f | TGT -> FWD:%.3f STRF:%.3f T:%.2f ",
                  acc_forward, acc_strafe, acc_theta * 180.0f / PI,
                  target_forward, target_strafe, target_turn * 180.0f / PI);

    // new world-frame odom
    Serial.printf("ODOM -> X:%.3f Y:%.3f Yaw:%.2f deg\n",
                  odom_x, odom_y, odom_theta * 180.0f / PI);
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(10);
  
  Serial6.begin(IMU_BAUD_RATE);
  Wire.begin(); Wire.setClock(400000); 

  FastLED.addLeds<LED_TYPE, LED_PIN, COLOR_ORDER>(leds, NUM_LEDS).setCorrection(TypicalLEDStrip);
  FastLED.setMaxPowerInVoltsAndMilliamps(5, 500); 
  FastLED.setBrightness(BRIGHTNESS); 
  FastLED.clear(); FastLED.show();

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  pca40.begin(); pca40.setPWMFreq(1600);
  pca60.begin();
  pca60.setOscillatorFrequency(27000000); 
  pca60.setPWMFreq(SERVO_FREQ);

  pca40.setPWM(M1A, 0, 0); pca40.setPWM(M1B, 0, 0);
  pca40.setPWM(M2A, 0, 0); pca40.setPWM(M2B, 0, 0);
  pca40.setPWM(M3A, 0, 0); pca40.setPWM(M3B, 0, 0);
  pca40.setPWM(M4A, 0, 0); pca40.setPWM(M4B, 0, 0);

  stopMotor(M5A, M5B);
  stopMotor(M6A, M6B);
  
 
  frontLift.init();
  backLift.init();

  targetGripAngle = gripOpen;
  targetArmAngle  = armUp;
  moveServo(PIN_GRIP, targetGripAngle);
  moveServo(PIN_ARM_SPEAR, targetArmAngle);

  pinMode(frontPneumatic, OUTPUT); pinMode(backPneumatic, OUTPUT);
  Serial.println("Calibrating IMU Boot Angle... Do not move.");
  unsigned long bootWait = millis();
  while(millis() - bootWait < 1500) { processIMU();
  }
  
  prev_imu_yaw_rad = imu_yaw_rad; 
  triggerBuzzer(100); 
  
  Serial.println("=========================================");
  Serial.println("--- RELATIVE TRAJECTORY SYSTEM READY ---");
  Serial.println("=========================================");
}

void loop() {
  processIMU();               
  readEncodersAndFuse();      
  readInput();                
  positionController();       
  mecanumControl();           
  pidCalculation();           
  outputMotors();             
  
  moveSpearServo();
  updateArmSequenceStateMachine();
  updateAsmeServo();
  updateMacroM();
  updateMacroN();
  updateLEDs();               
  updateBuzzer();

  frontLift.update();
  backLift.update();             
  printData();     

}
