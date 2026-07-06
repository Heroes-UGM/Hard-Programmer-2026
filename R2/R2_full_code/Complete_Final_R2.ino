#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <Encoder.h>
#include <FastLED.h>

// --- MICRO-ROS HEADERS ---
#include <micro_ros_arduino.h>#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <Encoder.h>
#include <FastLED.h>

// --- MICRO-ROS HEADERS ---
#include <micro_ros_arduino.h>
#include <stdio.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <nav_msgs/msg/odometry.h>
#include <geometry_msgs/msg/twist.h>
#include <geometry_msgs/msg/vector3.h>
#include <std_msgs/msg/int32.h> 

/* =========================================================
   ================= ODOMETRY TOGGLE =======================
   ========================================================= */
bool USE_DEADWHEELS = true; 
const float STRAFE_SKEW_FACTOR = 0.0; // Tune this if forward movement causes false strafing

/* =========================================================
   ================= HARDWARE CONFIG =======================
   ========================================================= */
Adafruit_PWMServoDriver pca40 = Adafruit_PWMServoDriver(0x40); // Wheel Motors PCA
Adafruit_PWMServoDriver pca60 = Adafruit_PWMServoDriver(0x60); // Mechanism PCA (Servos & DC Motors)

// Wheel Motors (PCA 0x40 Channels)
#define M1A 12 // Front Left
#define M1B 13
#define M2A 14 // Front Right
#define M2B 11
#define M3A 15 // Rear Right
#define M3B 10
#define M4A 4   // Rear Left
#define M4B 9  

// Lifting Motors (PCA 0x40 Channels)
#define M8A 5 // Front Lifting
#define M8B 8
#define M9A 6 // Back Lifting
#define M9B 7

// Auxiliary Mechanisms (PCA 0x60 Channels)
#define M5A 11 
#define M5B 10
#define M6A 8
#define M6B 13

// Hardware Pin Assignments (Direct Teensy Input/Output)
Encoder encM1(7 , 6); 
Encoder encM2(8 , 9);   
Encoder encM3(4 , 5);   
Encoder encM4(11,10);   

Encoder encD1(28, 29); // X (Strafe) 
Encoder encD2(36, 37); // Y (Forward) 

// Encoders (Teensy Pins)
Encoder encFront(3, 2); // 3 2
Encoder encBack(27, 26);    // 27 26

// Teensy Pins for Pneumatics
const int frontPneumatic = 23;
const int backPneumatic  = 22;

#define IR_PIN_1  21   // depan
#define IR_PIN_2  20   // tengah
#define IR_PIN_3  15   // belakang

/* =========================================================
   ================= SERVO CONFIGURATION ===================
   ========================================================= */
#define SERVOMIN   102 
#define SERVOMAX   512 
#define SERVO_FREQ 50 

#define PIN_GRIP 0
#define PIN_ARM_SPEAR 1
#define ASME_SERVO_PIN 2

// Calibration Parameters for ASME-04 Servo
#define ASME_SERVOMIN  102 
#define ASME_SERVOMAX  512 
#define SERVO_PHYSICAL_MAX 300 
#define SOFTWARE_LIMIT_MAX 300

// --- SPEAR MECHANISM CALIBRATION LIMITS ---
const int gripOpen  = 155;
const int gripClose = 53;
const int armUp     = 0;
const int armDown   = 97;

// Initialize current tracking angles to match their physical bootup position
int currentGripAngle = 155; // Matches gripOpen
int currentArmAngle = 0;   // Matches armUp

// Target destinations (the updater engine will smoothly step towards these)
int targetGripAngle = 155;  
int targetArmAngle = 0;    

unsigned long lastBaseServoTime = 0;
const unsigned long SERVO_STEP_DELAY = 15; // Speed control: 15ms per 1-degree increment

int servoState = 0; 
unsigned long servoTimer = 0;

// ASME Non-Blocking State Variables
int currentAsmeAngle = 0;
int targetAsmeAngle = 0;
int currentPulse = 102; 
int targetPulse = 102;
int stepDir = 1;
  
bool isServoMoving = false;          
unsigned long lastServoStepTime = 0;
int customStepDelay = 0; 

// Combination integer: 3-bit bitmask, range 0–7
//   Bit 0 (value 1) = IR1 triggered
//   Bit 1 (value 2) = IR2 triggered
//   Bit 2 (value 4) = IR3 triggered
//   0 = no obstacle on any sensor
//   7 = all three sensors triggered
int irCombination = 0;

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

// Global variables for Python Serial LED Control overrides
int customLedMode = 0;    // 0 = Auto/Chassis state, 1 = Manual override from Python
uint8_t customR = 0;
uint8_t customG = 0;
uint8_t customB = 0;

enum RobotState { IDLE, FORWARD_BACK, STRAFE, TURNING, STABILIZING, ESTOP, NAV2_DRIVE };
RobotState currentState = IDLE;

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

/* =========================================================
   ================= CONSTANTS & GEOMETRY ==================
   ========================================================= */
const float MOTOR_PPR = 7.0;
const float GEAR_RATIO = 19.2;
const float MTICKS_PER_REV = (MOTOR_PPR * 4.0) * GEAR_RATIO;
const float DTICKS_PER_REV = 2000.0; 

float L = 0.21; 
float W = 0.29;
float R = L + W;

float MotorR = 0.0475; 
float DeadR  = 0.03; 

const float MOTOR_SCALE = (2.0 * PI * MotorR) / MTICKS_PER_REV;
const float DEAD_SCALE  = (2.0 * PI * DeadR) / (DTICKS_PER_REV * 4.0);

const float DW_OFFSET_X = -0.07; 
const float DW_OFFSET_Y = -0.03; 
float prev_imu_yaw_rad = 0.0;

const float MAX_RPM = 425.0;
const int MAX_PWM = 3482;
const long IMU_BAUD_RATE = 9600;
float SPEED_LIMIT = 220.0;

// ==============================================================================
// LIFTING SYSTEM CONFIGURATION (Motor + Pneumatic)
// ==============================================================================
const int LIFT_MAX_PWM = 2000; // Renamed to avoid conflicts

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
  bool isElevated = false;   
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
  }

  void startManual(int speed) {
    encoder->write(0);
    timerStart = millis();
    state = STATE_MANUAL;
    setMotorSpeed(speed);
  }

  void stopManual() {
    setMotorSpeed(0);
    state = STATE_IDLE;
    unsigned long elapsed = millis() - timerStart;
    long currentEnc = encoder->read();
  }

  // --- ENCODER SEQUENCE MODES ---
  void triggerLiftSequence() {
    prepareTarget(liftTarget); // Uses instance-specific target
    state = STATE_SEQ_LIFT_MOVING;
    setPneumatic(false);
    isElevated = true;
  }

  void triggerRetractSequence() {
    setPneumatic(false); 
    sequenceTimer = millis();
    state = STATE_SEQ_RETRACT_WAIT_PNEUMATIC;
  }

  // --- TIME SEQUENCE MODES ---
  void triggerTimeLiftSequence() {
    sequenceTimer = millis();
    state = STATE_SEQ_TIME_LIFT_MOVING;
    setPneumatic(false);
    isElevated = true;
  }

  void triggerTimeRetractSequence() {
    setPneumatic(false);
    sequenceTimer = millis();
    state = STATE_SEQ_TIME_RETRACT_WAIT_PNEUMATIC;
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
        }
        break;

      case STATE_SEQ_LIFT_HOLDING:
        setMotorSpeed(activeHoldingPWM); 
        if (millis() - sequenceTimer >= PNEUMATIC_DELAY) {
          setMotorSpeed(0); 
          state = STATE_IDLE;
        }
        break;

      // ================= RETRACTING (ENCODER) =================
      case STATE_SEQ_RETRACT_WAIT_PNEUMATIC:
        if ((millis() - sequenceTimer >= PNEUMATIC_DELAY) && runPositionController()) {
          prepareTarget(retractTarget); // Uses instance-specific target
          state = STATE_SEQ_RETRACT_MOVING;
        }
        break;

      case STATE_SEQ_RETRACT_MOVING:
        if (runPositionController()) {
          sequenceTimer = millis();
          state = STATE_SEQ_RETRACT_HOLDING;
        }
        break;

      case STATE_SEQ_RETRACT_HOLDING:
        setMotorSpeed(activeHoldingPWM); 
        if (millis() - sequenceTimer >= 2000) {
          setMotorSpeed(0);
          isElevated = false;   // ← ADD: physically grounded
          state = STATE_IDLE;
        }
        break;

      // ================= LIFTING (TIME) =================
      case STATE_SEQ_TIME_LIFT_MOVING:
        setMotorSpeed(liftMaxPWM); 
        if (millis() - sequenceTimer >= TIME_SEQUENCE_DURATION) {
          setPneumatic(true); 
          sequenceTimer = millis();
          state = STATE_SEQ_TIME_LIFT_HOLDING; 
        }
        break;

      case STATE_SEQ_TIME_LIFT_HOLDING:
        setMotorSpeed(gravityBasePWM); 
        if (millis() - sequenceTimer >= PNEUMATIC_DELAY) {
          setMotorSpeed(0); 
          state = STATE_IDLE;
        }
        break;

      // ================= RETRACTING (TIME) =================
      case STATE_SEQ_TIME_RETRACT_WAIT_PNEUMATIC:
        if (millis() - sequenceTimer >= PNEUMATIC_DELAY) {
          sequenceTimer = millis();
          state = STATE_SEQ_TIME_RETRACT_MOVING;
        }
        break;

      case STATE_SEQ_TIME_RETRACT_MOVING:
        setMotorSpeed(-liftMaxPWM); 
        if (millis() - sequenceTimer >= TIME_SEQUENCE_DURATION) {
          sequenceTimer = millis();
          state = STATE_SEQ_TIME_RETRACT_HOLDING; 
       }
        break;

      case STATE_SEQ_TIME_RETRACT_HOLDING:
        setMotorSpeed(-gravityBasePWM); 
        if (millis() - sequenceTimer >= PNEUMATIC_DELAY) {
          setMotorSpeed(0);
          isElevated = false;   // ← ADD: physically grounded
          state = STATE_IDLE;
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
  "FRONT", M8A, M8B, frontPneumatic, &encFront,
  2350, // Lift max pwm 
  1600, // retract Max pwm
  600,  // Increased Hold PWM to counter weight/slip
  2300, // Specific Front target count
  0     // Front retract target
};

LiftMechanism backLift  = {
  "BACK",  M9A, M9B, backPneumatic,  &encBack,  
  2000, // Lift max pwm
  1800, //retract max pwm
  300,  // Hold PWM
  2350, // Specific Back target count
  0     // Back retract target
};

/* =========================================================
   ================= GLOBAL STATE ==========================
   ========================================================= */
unsigned long lastEncoderTime = 0;
unsigned long last_cmd_vel_time = 0;
const int INTERVAL = 20; 

float prevErr1 = 0, prevErr2 = 0, prevErr3 = 0, prevErr4 = 0;
float integral1 = 0, integral2 = 0, integral3 = 0, integral4 = 0;
float outRpm1 = 0, outRpm2 = 0, outRpm3 = 0, outRpm4 = 0;

long lastPosM1 = 0, lastPosM2 = 0, lastPosM3 = 0, lastPosM4 = 0;
long lastD1 = 0, lastD2 = 0;
float rpmM1 = 0, rpmM2 = 0, rpmM3 = 0, rpmM4 = 0;

float target_x = 0.0, target_y = 0.0, target_theta = 0.0; 
float odom_x = 0.0, odom_y = 0.0, odom_theta = 0.0; 

float Vx = 0, Vy = 0, Wz = 0; 
float current_Vx = 0, current_Vy = 0, current_Wz = 0;
float cmd_vx = 0, cmd_vy = 0, cmd_wz = 0; 

int frontPneumaticState = 0;
int backPneumaticState  = 0;

float w1 = 0, w2 = 0, w3 = 0, w4 = 0; 
// PID Constants for M1 (Front Left)
float Kp1 = 1.15, Ki1 = 0.23, Kd1 = 0.1;
// PID Constants for M2 (Front Right)
float Kp2 = 1.30, Ki2 = 0.75, Kd2 = 0.18;
// PID Constants for M3 (Rear Right)
float Kp3 = 1.15, Ki3 = 0.23, Kd3 = 0.1;
// PID Constants for M4 (Rear Left)
float Kp4 = 1.15, Ki4 = 0.23, Kd4 = 0.1;
//1.8/0.02/0.1

// --- STATE MACHINE CHASSIS MACRO M & N ---
bool runningMacroM = false;
int macroStep = 0;
unsigned long macroTimer = 0;

bool runningMacroN = false;
int macroStepN = 0;
unsigned long macroTimerN = 0;

uint8_t imuBuffer[11];
uint8_t imuIndex = 0;
float imu_yaw_rad = 0.0;
float imu_yaw_deg = 0.0;
float imu_offset_rad = 0.0;
bool is_imu_offset_initialized = false; 

bool eStopActive = false;
bool relativeMoveActive = false;
unsigned long settlingStartTime = 0;

// --- MANUAL CONTROL TIMER VARIABLES (M5 & M6) ---
unsigned long m5ManualStart = 0;
unsigned long m6ManualStart = 0;
bool m5ManualRunning = false;
bool m6ManualRunning = false;

// Auto Sequence Variables (Drivetrain Base Sequences)
int autoSequenceState = 0;
unsigned long autoSequenceTimer = 0;
int downSequenceState = 0;
unsigned long downSequenceTimer = 0;

/* =========================================================
   ================= MICRO-ROS VARIABLES ===================
   ========================================================= */
rcl_publisher_t odom_pub;
rcl_subscription_t cmd_vel_sub;
rcl_subscription_t fsm_sub;
rcl_publisher_t ir_pub;
rcl_subscription_t relative_move_sub;

nav_msgs__msg__Odometry odom_msg;
geometry_msgs__msg__Twist twist_msg;
geometry_msgs__msg__Vector3 relative_move_msg; // x=fwd(m), y=strafe(m), z=turn(rad)
std_msgs__msg__Int32 fsm_msg;
std_msgs__msg__Int32 ir_msg;

rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rcl_timer_t timer;

#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){error_loop();}}
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){}}

void error_loop(){
  while(1){
    fill_solid(leds, NUM_LEDS, CRGB::Red);
    FastLED.show();
    delay(100);
    FastLED.clear();
    FastLED.show();
    delay(100);
  }
}

void set_quaternion(float yaw, double* q) {
  q[0] = cos(yaw * 0.5); 
  q[1] = 0.0;            
  q[2] = 0.0;            
  q[3] = sin(yaw * 0.5); 
}

/* =========================================================
   ================= LOW LEVEL MECHANISMS ==================
   ========================================================= */
void runMotorCW(uint8_t pinA, uint8_t pinB) {
  pca60.setPWM(pinA, 0, MAX_PWM); pca60.setPWM(pinB, 0, 0); 
}

void runMotorCCW(uint8_t pinA, uint8_t pinB) {
  pca60.setPWM(pinA, 0, 0); pca60.setPWM(pinB, 0, MAX_PWM); 
}

void stopMotor(uint8_t pinA, uint8_t pinB) {
  pca60.setPWM(pinA, 0, 0); pca60.setPWM(pinB, 0, 0); 
}

void setServoAngleRaw(uint8_t pin, int angle) {
  uint16_t pulselen = map(angle, 0, SERVO_PHYSICAL_MAX, ASME_SERVOMIN, ASME_SERVOMAX);
  pca60.setPWM(pin, 0, pulselen);
}

void triggerBuzzer(int durationMs) {
  digitalWrite(BUZZER_PIN, HIGH);
  buzzerEndTime = millis() + durationMs;
}

void updateBuzzer() {
  if (millis() > buzzerEndTime) { digitalWrite(BUZZER_PIN, LOW); }
}

void zeroOdometry() {
  eStopActive = false;
  odom_x = 0; odom_y = 0; target_x = 0; target_y = 0; 
  odom_theta = imu_yaw_rad; target_theta = imu_yaw_rad; 
  prev_imu_yaw_rad = imu_yaw_rad;
  runningMacroM = false;
  runningMacroN = false;
  autoSequenceState = 0;
  downSequenceState = 0;
  frontLift.stopManual();
  backLift.stopManual();
  frontLift.prepareTarget(0);
  backLift.prepareTarget(0);
  activeArmState = ARM_IDLE;
  customLedMode = 0;
  stopMotor(M5A, M5B);
  stopMotor(M6A, M6B);
  m5ManualRunning = false; m6ManualRunning = false;
  triggerBuzzer(200); 
}

void commandForward(float distance) {
  // Move distance along the current orientation vector
  target_x = odom_x + distance * cos(odom_theta);
  target_y = odom_y + distance * sin(odom_theta);
  target_theta = odom_theta;
  
  currentState = FORWARD_BACK;
  settlingStartTime = 0;
}

void commandStrafe(float distance) {
  // Move distance perpendicular to the current orientation vector
  target_x = odom_x - distance * sin(odom_theta);
  target_y = odom_y + distance * cos(odom_theta);
  target_theta = odom_theta;
  
  currentState = STRAFE;
  settlingStartTime = 0;
}

void commandTurn(float angle_rad) {
  // Keep position pinned while turning to the new relative heading
  target_x = odom_x;
  target_y = odom_y;
  target_theta = odom_theta + angle_rad;
  
  while (target_theta > PI)  target_theta -= 2.0 * PI;
  while (target_theta < -PI) target_theta += 2.0 * PI;
  
  currentState = TURNING;
  settlingStartTime = 0;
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

/* =========================================================
   ================= SEQUENCES ENGINES =====================
   ========================================================= */
void moveAsmeServoNonBlocking(int targetAngle, int speedOverride = 0) {
  targetAngle = constrain(targetAngle, 0, SOFTWARE_LIMIT_MAX);
  targetAsmeAngle = targetAngle;
  customStepDelay = speedOverride;
  
  // FIXED: Changed to ascending order (ASME_SERVOMIN to ASME_SERVOMAX)
  currentPulse = map(currentAsmeAngle, 0, SERVO_PHYSICAL_MAX, ASME_SERVOMIN, ASME_SERVOMAX);
  targetPulse  = map(targetAsmeAngle, 0, SERVO_PHYSICAL_MAX, ASME_SERVOMIN, ASME_SERVOMAX);
  
  stepDir = (targetPulse > currentPulse) ? 1 : -1;
  isServoMoving = true; 
  
  if (currentPulse == targetPulse) {
    isServoMoving = false; 
  }
}

void updateAsmeServo() {
  if (!isServoMoving) return; 
  
  unsigned long currentTime = millis();
  int tempAngle = map(currentPulse, ASME_SERVOMIN, ASME_SERVOMAX, 0, SERVO_PHYSICAL_MAX);
  
  int stepDelay = (customStepDelay > 0) ? customStepDelay : ((stepDir == 1) ? 18 : ((tempAngle < 120) ? 15 : 12));

  if (currentTime - lastServoStepTime >= (unsigned long)stepDelay) {
    lastServoStepTime = currentTime;
    
    int stepSize = 1; 
    if (targetAsmeAngle == 45) stepSize = 1;
    
    // FIXED: Subtraction used to find remaining distance
    int currentJump = min((int)abs(targetPulse - currentPulse), stepSize);
    
    currentPulse += (stepDir * currentJump);
    pca60.setPWM(ASME_SERVO_PIN, 0, currentPulse);
    
    currentAsmeAngle = map(currentPulse, ASME_SERVOMIN, ASME_SERVOMAX, 0, SERVO_PHYSICAL_MAX);
    
    if (currentPulse == targetPulse) {
      currentAsmeAngle = targetAsmeAngle;
      isServoMoving = false; 
    }
  }
}

void updateSpearServos() {
  if (servoState == 0) return; 

  unsigned long now = millis();
  switch (servoState) {
    case 10:
      moveServo(PIN_GRIP, gripOpen);
      servoState = 11;
      servoTimer = now;
      break;
    case 11:
      if (now - servoTimer > 1000) { 
      moveServo(PIN_ARM_SPEAR, armDown);
      servoState = 0;
      }
      break;
    case 20:
      moveServo(PIN_GRIP, gripClose);
      servoTimer = now;
      servoState = 21;
      break;
    case 21:
      if (now - servoTimer > 1000) { 
        moveServo(PIN_ARM_SPEAR, armUp);
        servoState = 0;
      }
      break;
    case 30:
        moveServo(PIN_GRIP, gripOpen);
        servoState = 31;
        servoTimer = now;
      break;
    case 31:
      if (now - servoTimer > 1000) { 
        moveServo(PIN_ARM_SPEAR, armDown);
        servoState = 0;
      }
      break;
    case 40:
      moveServo(PIN_ARM_SPEAR, armUp);
      servoState = 0; 
      break;
    case 90:
      {
        int tempGrip = constrain(currentGripAngle + 3, 0, 180);
        int tempArm = constrain(currentArmAngle + 3, 0, 180);
        pca60.setPWM(PIN_GRIP, 0, map(tempGrip, 0, 180, SERVOMIN, SERVOMAX));
        pca60.setPWM(PIN_ARM_SPEAR, 0, map(tempArm, 0, 180, SERVOMIN, SERVOMAX));
      }
      servoTimer = now; servoState = 91;
      break;
    case 91:
      if (now - servoTimer > 150) {
        moveServo(PIN_GRIP, currentGripAngle); 
        moveServo(PIN_ARM_SPEAR, currentArmAngle); 
        servoState = 0;
      }
      break;
  }
}

void updateArmSequenceStateMachine() {
  if (activeArmState ==ARM_IDLE) return;
  unsigned long now = millis();

  switch (activeArmState) {
    // ==========================================
    // SEQUENCE 1: Grab Put Up
    // ==========================================
    case STATE_S1_START:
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
        activeArmState = ARM_IDLE; 
      }
      break;

    // ==========================================
    // SEQUENCE 2: Arm Down Without Box
    // ==========================================
    case STATE_S2_START:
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
        activeArmState = ARM_IDLE; 
      }
      break;

    // ==========================================
    // SEQUENCE 3: Grab Box on Robot
    // ==========================================
    case STATE_S3_START:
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
        activeArmState = ARM_IDLE; 
      }
      break;

    // ==========================================
    // SEQUENCE 4: Place Box from up
    // ==========================================
    case STATE_S4_START:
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
        activeArmState = ARM_IDLE;
      }
      break;

    // ==========================================
    // SEQUENCE 5: Grab Box Only
    // ==========================================
    case STATE_S5_START:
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
        activeArmState = ARM_IDLE;
      }
      break;

    // ==========================================
    // SEQUENCE 6: Prepare Box From Down
    // ==========================================
    case STATE_S6_START:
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
        activeArmState = ARM_IDLE;
      }
      break;

    default: activeArmState = ARM_IDLE; break;
  }
}

void updateDownSequence() {
  if (downSequenceState == 0 || eStopActive) return;

  switch (downSequenceState) {

    // ── STEP 1: Approach position ─────────────────────────────────────
    case 1:
      startRelativeMove(0.40, 0.0, 0.0);
      downSequenceState = 2;
      break;

    // ── STEP 2: Wait arrival → trigger FRONT lift ────────────────────
    case 2:
      if (currentState == IDLE) {
        frontLift.triggerLiftSequence();
        USE_DEADWHEELS    = false;
        downSequenceTimer = millis();
        downSequenceState = 3;
      }
      break;

    // ── STEP 3: Wait lift → move forward ────────────────────────────
    case 3:
      if (millis() - downSequenceTimer >= 1600) {
        startRelativeMove(0.50, 0.0, 0.0);
        downSequenceState = 4;
      }
      break;

    // ── STEP 4: Wait arrival → trigger BACK lift ────────────────────
    case 4:
      if (currentState == IDLE) {
        backLift.triggerLiftSequence();
        downSequenceTimer = millis();
        downSequenceState = 5;
      }
      break;

    // ── STEP 5: Wait lift → move forward ────────────────────────────
    case 5:
      if (millis() - downSequenceTimer >= 1600) {
        startRelativeMove(0.30, 0.0, 0.0);
        downSequenceState = 6;
      }
      break;

    // ── STEP 6: Wait arrival → retract FRONT ────────────────────────
    case 6:
      if (currentState == IDLE) {
        frontLift.triggerRetractSequence();
        backLift.triggerRetractSequence();
        downSequenceTimer = millis();
        downSequenceState = 7;
      }
      break;

    // ── STEP 7: Wait retract → retract BACK ─────────────────────────
    case 7:
      if (millis() - downSequenceTimer >= 1600) {
        USE_DEADWHEELS    = true;
        triggerBuzzer(300);
        downSequenceState = 0;
      }
      break;
  }
}

/* =========================================================
   ================= MICRO-ROS CALLBACKS ===================
   ========================================================= */
// cmd_vel_callback — swap x/y mapping to match new Vx=forward, Vy=strafe
void cmd_vel_callback(const void * msgin) {
  const geometry_msgs__msg__Twist * msg = (const geometry_msgs__msg__Twist *)msgin;
  cmd_vx =  msg->linear.x * 100.0;  // +x → forward
  cmd_vy =  -msg->linear.y * 100.0;  // +y → strafe right
  cmd_wz =  msg->angular.z * 100.0;
  last_cmd_vel_time = millis();
}

void relative_move_callback(const void * msgin) {
  const geometry_msgs__msg__Vector3 * msg = (const geometry_msgs__msg__Vector3 *)msgin;
  if (eStopActive) return;

  bool cmdVelFresh   = (millis() - last_cmd_vel_time < 150);
  bool cmdVelNonZero = (cmd_vx != 0.0f || cmd_vy != 0.0f || cmd_wz != 0.0f);
  if (cmdVelFresh && cmdVelNonZero) {
    return;
  }

  relativeMoveActive = true;
  startRelativeMove((float)msg->x, (float)msg->y, (float)msg->z);
}

void fsm_callback(const void * msgin) {
  const std_msgs__msg__Int32 * msg = (const std_msgs__msg__Int32 *)msgin;
  int cmd = msg->data;
  
  switch (cmd) {
    // --- PNEUMATICS CONTROL ---
    case 10: 
      digitalWrite(frontPneumatic, HIGH); 
      break; 
    case 11: 
      digitalWrite(frontPneumatic, LOW);  
      break; 
    case 12: 
      digitalWrite(backPneumatic, HIGH);  
      break; 
    case 13: 
      digitalWrite(backPneumatic, LOW);   
      break; 
    case 14: 
      digitalWrite(frontPneumatic, HIGH); 
      digitalWrite(backPneumatic, HIGH); 
      break; 
    case 15: 
      digitalWrite(frontPneumatic, LOW);  
      digitalWrite(backPneumatic, LOW);  
      break; 
    
    // --- BASE SERVO ROUTINES ---
    case 30: 
      if (servoState == 0) servoState = 10; 
      break; 
    case 31: 
      if (servoState == 0) servoState = 20; 
      break; 
    case 32: 
      if (servoState == 0) servoState = 30; 
      break; 
    case 33: 
      if (servoState == 0) servoState = 40; 
      break; 
    case 34: 
      if (servoState == 0) servoState = 90; 
      break;
    
    // --- AUTONOMOUS DRIVE SEQUENCE ---
    case 40: 
      if (currentState == IDLE && !runningMacroN) {
        runningMacroN = true;
        macroStepN = 1;
      }
      break; 
    case 41: 
      if (!eStopActive && downSequenceState == 0) downSequenceState = 1;
      break;
    // --- MECHANISMS SEQUENCES EXECUTION ---
    case 51: 
      if (activeArmState == ARM_IDLE) { activeArmState = STATE_S1_START; isArmDelayPhase = false; } 
      break;
    case 52: 
      if (activeArmState == ARM_IDLE) { activeArmState = STATE_S2_START; isArmDelayPhase = false; } 
      break;
    case 53: 
      if (activeArmState == ARM_IDLE) { activeArmState = STATE_S3_START; isArmDelayPhase = false; } 
      break;
    case 54: 
      if (activeArmState == ARM_IDLE) { activeArmState = STATE_S4_START; isArmDelayPhase = false; } 
      break;
    case 55: 
      if (activeArmState == ARM_IDLE) { activeArmState = STATE_S5_START; isArmDelayPhase = false; } 
      break;
    case 56: 
      if (activeArmState == ARM_IDLE) { activeArmState = STATE_S6_START; isArmDelayPhase = false; } 
      break;
    
    // --- MECHANISM MANUAL MOTOR CONTROLS ---
    case 61: 
      if (activeArmState == ARM_IDLE && !eStopActive) { 
        runMotorCW(M5A, M5B); 
        m5ManualRunning = true; 
        m5ManualStart = millis(); 
      }
      break;
    case 62: 
    if (activeArmState == ARM_IDLE && !eStopActive) { 
      runMotorCCW(M5A, M5B); 
      m5ManualRunning = true; 
      m5ManualStart = millis(); 
    }
      break;
    case 60: 
      stopMotor(M5A, M5B); 
      m5ManualRunning = false; 
    break;
    case 70: 
      stopMotor(M6A, M6B); 
      m6ManualRunning = false; 
    break;
    case 71: 
    if (activeArmState == ARM_IDLE && !eStopActive) { 
      runMotorCW(M6A, M6B); 
      m6ManualRunning = true; 
      m6ManualStart = millis(); 
    }
    break;
    case 72: 
    if (activeArmState == ARM_IDLE && !eStopActive) { 
      runMotorCCW(M6A, M6B); 
      m6ManualRunning = true; 
      m6ManualStart = millis(); 
    }
    break;
    
    // --- LIFT SYSTEM (ENCODER/SEQUENCE DRIVEN) ---
    case 100: 
      frontLift.triggerLiftSequence(); 
      break;
    case 101: 
      backLift.triggerLiftSequence(); 
      break;
    case 102: 
      frontLift.triggerRetractSequence(); 
      break;
    case 103: 
      backLift.triggerRetractSequence(); 
      break;
    case 104: 
      frontLift.triggerLiftSequence(); 
      backLift.triggerLiftSequence(); 
      break;
    case 105: 
      frontLift.triggerRetractSequence(); 
      backLift.triggerRetractSequence(); 
      break;

    // --- LIFT SYSTEM (TIME-BASED) ---
    case 110: 
      frontLift.triggerTimeLiftSequence(); 
      break;
    case 111: 
      backLift.triggerTimeLiftSequence(); 
      break;
    case 112: 
      frontLift.triggerTimeRetractSequence(); 
      break;
    case 113: 
      backLift.triggerTimeRetractSequence(); 
      break;
    case 114: 
      frontLift.triggerTimeLiftSequence(); 
      backLift.triggerTimeLiftSequence(); 
      break;
    case 115: 
      frontLift.triggerTimeRetractSequence(); 
      backLift.triggerTimeRetractSequence(); 
      break;

    // --- CHASSIS MACROS M & N ---
    case 201:
      if (currentState == IDLE && !runningMacroM) {
        runningMacroM = true;
        macroStep = 1;
      }
      break;
    case 202:
      if (currentState == IDLE && !runningMacroN) {
        runningMacroN = true;
        macroStepN = 1;
      }
      break;


    // --- MANUAL LIFT OVERRIDES ---
    case 4001: 
      frontLift.startManual(LIFT_MAX_PWM); 
      break;
    case 4002: 
      frontLift.startManual(-LIFT_MAX_PWM); 
      break;
    case 4000: 
      frontLift.stopManual(); 
      break;
    case 4011: 
      backLift.startManual(LIFT_MAX_PWM); 
      break;
    case 4012: 
      backLift.startManual(-LIFT_MAX_PWM); 
      break;
    case 4010: 
      backLift.stopManual(); 
      break;
    
    // --- MANUAL PNEUMATIC OVERRIDES ---
    case 4021: 
      frontLift.setPneumatic(true); 
      break;
    case 4020: 
      frontLift.setPneumatic(false); 
      break;
    case 4031: 
      backLift.setPneumatic(true); 
      break;
    case 4030: 
      backLift.setPneumatic(false); 
      break;
    
    case 98: 
      zeroOdometry(); 
      break; 
    
    // --- SYSTEM EMERGENCY STOP ---
    case 99:{ 
          eStopActive = !eStopActive;
          runningMacroM = 0;
          runningMacroN = 0;
          autoSequenceState = 0;
          downSequenceState = 0;
          frontLift.stopManual();
          backLift.stopManual();
          frontLift.prepareTarget(0);
          backLift.prepareTarget(0);
          activeArmState = ARM_IDLE;
          customLedMode = 0;
          stopMotor(M5A, M5B);
          stopMotor(M6A, M6B);
          m5ManualRunning = false; m6ManualRunning = false;
          target_x = odom_x;
          target_y = odom_y;
          target_theta = odom_theta;
          triggerBuzzer(600);
      }
      break;

    // --- RANGE PASSTHROUGH & DEFAULT ACTIONS ---
    default:
      // Dynamic ASME Servo Multi-parameter Range Passing
      if (cmd >= 1000 && cmd <= 1300) { 
        moveAsmeServoNonBlocking(cmd - 1000); 
      } 
      if (cmd >= 3000 && cmd <= 3300) { 
        moveServo(PIN_ARM_SPEAR, cmd - 3000); 
      } 
      else if (cmd >= 3500 && cmd <= 3800) {
        moveServo(PIN_GRIP, cmd - 3500); 
      }
      break;
  }
  
  // Triggers feedback buzzer for every executed command code
  triggerBuzzer(50);
}

void timer_callback(rcl_timer_t * timer, int64_t last_call_time) {
  RCLC_UNUSED(last_call_time);
  if (timer != NULL) {
    int64_t time_ns = rmw_uros_epoch_nanos();
    odom_msg.header.stamp.sec = time_ns / 1000000000LL;
    odom_msg.header.stamp.nanosec = time_ns % 1000000000LL;
    
    odom_msg.pose.pose.position.x = odom_x;
    odom_msg.pose.pose.position.y = odom_y;
    odom_msg.pose.pose.position.z = 0.0;
    
    double q[4];
    set_quaternion(odom_theta, q);
    odom_msg.pose.pose.orientation.w = q[0];
    odom_msg.pose.pose.orientation.x = q[1];
    odom_msg.pose.pose.orientation.y = q[2];
    odom_msg.pose.pose.orientation.z = q[3];

    odom_msg.twist.twist.linear.x = current_Vx / 100.0;
    odom_msg.twist.twist.linear.y = current_Vy / 100.0;
    odom_msg.twist.twist.angular.z = current_Wz / 100.0;

    RCSOFTCHECK(rcl_publish(&odom_pub, &odom_msg, NULL));
  }
}

void readIRSensors() {
  // KY-032 is active LOW: LOW = obstacle detected, HIGH = clear
  // Invert with ! so bit = 1 means obstacle present (more intuitive)
  bool ir1 = !digitalRead(IR_PIN_1);
  bool ir2 = !digitalRead(IR_PIN_2);
  bool ir3 = !digitalRead(IR_PIN_3);

  irCombination = (ir3 << 2) | (ir2 << 1) | ir1;

  // Publish over microROS
  ir_msg.data = irCombination;
  RCSOFTCHECK(rcl_publish(&ir_pub, &ir_msg, NULL));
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
    else if (currentState == NAV2_DRIVE) {
      uint8_t wave = beatsin8(40, 50, 255);
      fill_solid(leds, NUM_LEDS, CHSV(160, 255, wave)); 
    }
    else if (currentState == IDLE) {
      uint8_t breath = beatsin8(20, 60, 255); 
      fill_solid(leds, NUM_LEDS, CHSV(96, 255, breath)); 
    } 
    else if (currentState == FORWARD_BACK) {
      fill_solid(leds, NUM_LEDS, CRGB::Blue); 
    }
    else if (currentState == STRAFE) {
      fill_solid(leds, NUM_LEDS, CRGB::Yellow); 
    }
    else if (currentState == TURNING) {
      fill_solid(leds, NUM_LEDS, CRGB::Purple); 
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
          imu_yaw_deg = (yaw_raw / 32768.0f) * 180.0f;
          float raw_yaw_rad = imu_yaw_deg * (PI / 180.0f);

          if (!is_imu_offset_initialized) {
            imu_offset_rad = raw_yaw_rad;
            is_imu_offset_initialized = true;
          }

          float relative_yaw = raw_yaw_rad - imu_offset_rad;
          while (relative_yaw >  PI) relative_yaw -= 2.0 * PI;
          while (relative_yaw < -PI) relative_yaw += 2.0 * PI;

          imu_yaw_rad = relative_yaw; 
        }
      }
    }        
  }
}
        
void readEncodersAndFuse() {
  unsigned long currentTime = millis();
  unsigned long deltaTime = currentTime - lastEncoderTime;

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

    odom_theta = imu_yaw_rad; 
    float dTheta = odom_theta - prev_imu_yaw_rad;
    while (dTheta >  PI) dTheta -= 2.0 * PI;
    while (dTheta < -PI) dTheta += 2.0 * PI;
    prev_imu_yaw_rad = odom_theta;

    float dX_forward = 0.0;
    float dY_left = 0.0;

  bool pneumaticsDeployed = digitalRead(frontPneumatic) || digitalRead(backPneumatic);

  // AFTER — reads actual physical elevation state
  bool robotElevated = frontLift.isElevated || backLift.isElevated;

  if (USE_DEADWHEELS && !robotElevated) {
      float rawStrafe  = dd1 * DEAD_SCALE; 
      float rawForward = dd2 * DEAD_SCALE; 

      rawStrafe -= (rawForward * STRAFE_SKEW_FACTOR);
      dX_forward = rawForward - (dTheta * DW_OFFSET_Y); 
      dY_left    = -(rawStrafe - (dTheta * DW_OFFSET_X)); 
    } 
    else {
      float dist_FL = dm1 * MOTOR_SCALE; float dist_FR = dm2 * MOTOR_SCALE;
      float dist_RR = dm3 * MOTOR_SCALE; float dist_RL = dm4 * MOTOR_SCALE;
      
      dX_forward = ( dist_FL + dist_FR + dist_RL + dist_RR) / 4.0;
      dY_left    = -( dist_FL - dist_FR - dist_RL + dist_RR) / 4.0;
    }

    odom_x += dX_forward * cos(odom_theta) - dY_left * sin(odom_theta);
    odom_y += dX_forward * sin(odom_theta) + dY_left * cos(odom_theta);
    
    lastEncoderTime = currentTime;
  }
}

// Function to start a relative positional move
void startRelativeMove(float fwd_delta, float strf_delta, float turn_delta) {
  relativeMoveActive = true;
  // 2D Rotation Matrix: Transforms local robot displacements into world coordinates
  float delta_x_world = fwd_delta * cos(odom_theta) - strf_delta * sin(odom_theta);
  float delta_y_world = fwd_delta * sin(odom_theta) + strf_delta * cos(odom_theta);
  
  // Set absolute targets relative to current real-time odometry values
  target_x = odom_x + delta_x_world;
  target_y = odom_y + delta_y_world;
  target_theta = odom_theta + turn_delta;
  
  // Normalize target heading to keep it within [-PI, PI]
  while (target_theta > PI)  target_theta -= 2.0 * PI;
  while (target_theta < -PI) target_theta += 2.0 * PI;
  
  // Reset settling timer to let the position controller guide the chassis
  settlingStartTime = 0;
  
  // Determine dominant state for telemetry and LED feedback indicators
  if (abs(turn_delta) > 0.05) {
    currentState = TURNING;
  } else if (abs(strf_delta) > abs(fwd_delta)) {
    currentState = STRAFE;
  } else {
    currentState = FORWARD_BACK;
  }
}

// Function to process Chassis Macros continuously
void updateChassisMacros() {
  if(!runningMacroM && !runningMacroN) return;
  if (runningMacroM) {
  switch (macroStep) {
    case 1: 
      startRelativeMove(0, 0, 0);
      moveServo(PIN_ARM_SPEAR, armDown);
      macroTimer = millis();
      macroStep = 2;
      break;

     case 2:
        // Beri jeda waktu fisik (misal: 600ms) agar lengan benar-benar turun
        if (millis() - macroTimer > 600) {
        startRelativeMove(-0.70, -1.20, 0.0);
        macroStep = 3;
        }
        break; 
        case 3:
          if (currentState == IDLE) {
            startRelativeMove(-.20, 0.0, 0.0);
            macroStep = 4;
            return;
          }
          break;
        case 4:
          if (currentState == IDLE) {
            startRelativeMove(0.0, -0.03, 0.0);
            macroStep = 5;
            return;
          }
          break;
        case 5: 
          if (currentState == IDLE) {
            startRelativeMove(0.0, 0.0, 0);  
            moveServo(PIN_GRIP, gripClose);
            macroTimer = millis(); 
            macroStep = 6;
          }
          break;
        case 6: 
          if (millis() - macroTimer > 500) { 
            startRelativeMove(0, 0, 0);
            moveServo(PIN_ARM_SPEAR, armUp);
            macroTimer = millis();
            macroStep = 7;
          }
          break;
        case 7: 
          if (millis() - macroTimer > 600) {
            startRelativeMove(0.5, 0.0, 0.0); 
            macroStep = 8;
          }
          break;
        case 8: 
          if (currentState == IDLE) {
            if (macroTimer == 0){ macroTimer = millis();}
            else if (millis() - macroTimer > 1000) { 
              startRelativeMove(0.0, 0.0, 180.0 * (PI / 180.0));
              macroStep = 9;
            }
          } else {
            macroTimer = 0;
          }
          break;

        case 9: 
          if (currentState == IDLE) {
            triggerBuzzer(300); 
            runningMacroM = false; 
            macroStep = 0;
          }
          break;
      }
    }

  if (runningMacroN) {
    switch (macroStepN) {
    case 1: 
      frontLift.triggerLiftSequence();
      backLift.triggerLiftSequence();
      USE_DEADWHEELS = false; 
      macroTimerN = millis();
      macroStepN = 2;
      break;
    case 2:
      if (millis() - macroTimerN >= 1600) {
        startRelativeMove(0.45, 0.0, 0.0);
        macroStepN = 3;
      }
      break;
    case 3:
      if (currentState == IDLE) {
        frontLift.triggerRetractSequence();
        macroTimerN = millis(); 
        macroStepN = 4;
      }
      break;
    case 4:
      if (millis() - macroTimerN >= 1600) {
        startRelativeMove(0.44, 0.0, 0.0);
        macroStepN = 5;
      }
      break;
    case 5:
      if (currentState == IDLE) {
        backLift.triggerRetractSequence();
        macroTimerN = millis(); 
        macroStepN = 6;
      }
      break;
    case 6:
      if (millis() - macroTimerN >= 1600) {
        startRelativeMove(0.20, 0.0, 0.0);
        macroStepN = 7;
      }
      break;
    case 7:
      if (currentState == IDLE) {
        triggerBuzzer(300); 
        runningMacroN = false; 
        USE_DEADWHEELS = true;
        macroStepN = 0;
      }
      break;
    }
  }
}

/* =========================================================
   ============== SMOOTH TRAPEZOIDAL PID ===================
   ========================================================= */
void positionController() {
  if (eStopActive) {
    Vx = 0; Vy = 0; Wz = 0;
    current_Vx = 0; current_Vy = 0; current_Wz = 0;
    currentState = ESTOP;
    return;
  }

  float errX     = target_x - odom_x;
  float errY     = target_y - odom_y;
  float errTheta = target_theta - odom_theta;
  while (errTheta >  PI) errTheta -= 2.0 * PI;
  while (errTheta < -PI) errTheta += 2.0 * PI;

  // Rotate world-frame errors into robot body frame
  float err_local_fwd    =  errX * cos(odom_theta) + errY * sin(odom_theta);
  float err_local_strafe = -errX * sin(odom_theta) + errY * cos(odom_theta);

  float Kp_forward = 100.0;
  float Kp_strafe  = 130.0;
  float Kp_ang     = 140.0;

  // Vx = forward, Vy = strafe — matches mecanumControl convention
  float target_Vx = err_local_fwd    * Kp_forward;
  float target_Vy = err_local_strafe * Kp_strafe;
  float target_Wz = errTheta * Kp_ang;

  float distanceErr = sqrt((errX * errX) + (errY * errY));

  float DECEL_FACTOR = 350.0;
  float dist_speed_limit    = sqrt(2.0 * DECEL_FACTOR * distanceErr);
  float dynamic_speed_limit = min(SPEED_LIMIT, max(15.0f, dist_speed_limit));

  float target_mag = sqrt(target_Vx * target_Vx + target_Vy * target_Vy);
  if (target_mag > dynamic_speed_limit) {
    target_Vx = (target_Vx / target_mag) * dynamic_speed_limit;
    target_Vy = (target_Vy / target_mag) * dynamic_speed_limit;
  }
  target_Wz = constrain(target_Wz, -dynamic_speed_limit, dynamic_speed_limit);

  if (distanceErr < 0.01 && abs(errTheta) < (0.9 * (PI / 180.0))) {
    currentState = IDLE;
    target_Vx = 0; target_Vy = 0; target_Wz = 0;
    settlingStartTime = 0;
  }
  else if (distanceErr < 0.015 && abs(errTheta) < (1.5 * (PI / 180.0))) {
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
    if (abs(errTheta) > (2.0 * (PI / 180.0)) &&
        abs(target_Wz) > abs(target_Vx) &&
        abs(target_Wz) > abs(target_Vy)) {
      currentState = TURNING;
    }
    // Vy is now strafe, so STRAFE when Vy dominates
    else if (abs(target_Vy) > abs(target_Vx)) currentState = STRAFE;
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
  float vx = Vx / 100.0;  // forward (+vx = forward)
  float vy = Vy / 100.0;  // strafe  (+vy = left)
  float wz = Wz / 100.0;  // turn    (+wz = CCW)
  float A = L + W;

  // Sign inversion on vy forces +vy to push the chassis leftward
  w1 = (vx - vy - A*wz);  // FL
  w2 = (vx + vy + A*wz);  // FR
  w3 = (vx - vy + A*wz);  // RR
  w4 = (vx + vy - A*wz);  // RL

  float maxVal = max(max(abs(w1), abs(w2)), max(abs(w3), abs(w4)));
  if (maxVal > 1.0) { w1 /= maxVal; w2 /= maxVal; w3 /= maxVal; w4 /= maxVal; }
  w1 *= MAX_RPM; w2 *= MAX_RPM; w3 *= MAX_RPM; w4 *= MAX_RPM;
}

void pidCalculation() {
  float dt = INTERVAL / 1000.0;
  
  // Updated lambda function signature to receive unique PID values
  auto calc = [&](float target, float current, float &prevErr, float &integral, float &pwmOut, float kp, float ki, float kd) {
    if (target == 0) {
      pwmOut = 0; 
      integral = 0; 
      prevErr = 0; 
      return;
    }
    float err = target - current;
    integral += err * dt;
    integral = constrain(integral, -1200, 1200); 
    float derivative = (err - prevErr) / dt;
    
    // Uses the passed distinct parameters
    pwmOut = target + (kp * err) + (ki * integral) + (kd * derivative);
    prevErr = err;
    pwmOut = constrain(pwmOut, -MAX_RPM, MAX_RPM);
  };

  // Pass individual PID constants down to each respective wheel loop
  calc(w1, rpmM1, prevErr1, integral1, outRpm1, Kp1, Ki1, Kd1);
  calc(w2, rpmM2, prevErr2, integral2, outRpm2, Kp2, Ki2, Kd2);
  calc(w3, rpmM3, prevErr3, integral3, outRpm3, Kp3, Ki3, Kd3); 
  calc(w4, rpmM4, prevErr4, integral4, outRpm4, Kp4, Ki4, Kd4);
}

int rpmToPWM(float rpm) { 
  if (abs(rpm) < 1.0) return 0; 
  int pwm = (abs(rpm) * MAX_PWM) / MAX_RPM; 
  int MIN_FRICTION_PWM = 125; 
  if (pwm > 0 && pwm < MIN_FRICTION_PWM) pwm = MIN_FRICTION_PWM;
  return constrain(pwm, 0, MAX_PWM);
}

void driveMotor(uint8_t chA, uint8_t chB, float rpm) {
  int pwm = rpmToPWM(rpm);
  if (rpm > 0)      { pca40.setPWM(chA, 0, pwm); pca40.setPWM(chB, 0, 0); } 
  else if (rpm < 0) { pca40.setPWM(chA, 0, 0);   pca40.setPWM(chB, 0, pwm); } 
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
   ================= SETUP & MAIN LOOP =====================
   ========================================================= */
void setup() {
  delay(2000);
  set_microros_transports(); 

  unsigned long serialWait = millis();
  while (!Serial && (millis() - serialWait < 3000)) { 
    delay(10); 
  }
  delay(500); 

  Serial6.begin(IMU_BAUD_RATE); 
  Wire.begin(); Wire.setClock(400000); 

  FastLED.addLeds<LED_TYPE, LED_PIN, COLOR_ORDER>(leds, NUM_LEDS).setCorrection(TypicalLEDStrip);
  FastLED.setMaxPowerInVoltsAndMilliamps(5, 500); 
  FastLED.setBrightness(BRIGHTNESS); 
  FastLED.clear(); FastLED.show();

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  // IR Sensors
  pinMode(IR_PIN_1, INPUT);
  pinMode(IR_PIN_2, INPUT);
  pinMode(IR_PIN_3, INPUT);

  pca40.begin(); pca40.setPWMFreq(1600);
  
  pca60.begin();
  pca60.setOscillatorFrequency(27000000); 
  pca60.setPWMFreq(SERVO_FREQ);  
  
  // Base Servo Initialization
  int pulseGrip = map(currentGripAngle, 0, 180, SERVOMIN, SERVOMAX);
  pca60.setPWM(PIN_GRIP, 0, pulseGrip);
  int pulseArm = map(currentArmAngle, 0, 180, SERVOMIN, SERVOMAX);
  pca60.setPWM(PIN_ARM_SPEAR, 0, pulseArm);

  // ASME Servo Initialization
  setServoAngleRaw(ASME_SERVO_PIN, currentAsmeAngle);
  
  frontLift.init();
  backLift.init();

  // Aux DC Motors Safe Mode Initialization
  stopMotor(M5A, M5B);
  stopMotor(M6A, M6B);
  

  pinMode(frontPneumatic, OUTPUT); pinMode(backPneumatic, OUTPUT);
  digitalWrite(frontPneumatic, LOW); digitalWrite(backPneumatic, LOW);

  unsigned long bootWait = millis();
  while(millis() - bootWait < 1500) { processIMU(); }
  odom_theta = imu_yaw_rad; target_theta = imu_yaw_rad; 
  prev_imu_yaw_rad = imu_yaw_rad; 
  triggerBuzzer(100); 

  while (rmw_uros_ping_agent(100, 1) != RCL_RET_OK) {
    fill_solid(leds, NUM_LEDS, CRGB::Blue);
    FastLED.show();
    delay(100);
    FastLED.clear();
    FastLED.show();
    delay(100);
  }
  rmw_uros_sync_session(1000);
  fill_solid(leds, NUM_LEDS, CRGB::Green);
  FastLED.show();
  delay(500);

  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "teensy_base_node", "", &support));

  RCCHECK(rclc_publisher_init_default(&odom_pub, &node, 
          ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "/teensy_odom_raw"));
  RCCHECK(rclc_publisher_init_default(&ir_pub, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32),"/ir_sensors"));
  RCCHECK(rclc_subscription_init_default(&cmd_vel_sub, &node, 
          ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "/cmd_vel"));
  RCCHECK(rclc_subscription_init_default(&fsm_sub, &node, 
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32), "/fsm_command"));
  RCCHECK(rclc_subscription_init_default(&relative_move_sub, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Vector3), "/relative_move"));

  RCCHECK(rclc_timer_init_default(&timer, &support, RCL_MS_TO_NS(20), timer_callback));
  
  odom_msg.header.frame_id.data = (char * ) "odom";
  odom_msg.header.frame_id.size = strlen(odom_msg.header.frame_id.data);
  odom_msg.header.frame_id.capacity = odom_msg.header.frame_id.size + 1;

  odom_msg.child_frame_id.data = (char * ) "base_link";
  odom_msg.child_frame_id.size = strlen(odom_msg.child_frame_id.data);
  odom_msg.child_frame_id.capacity = odom_msg.child_frame_id.size + 1;
  
  RCCHECK(rclc_executor_init(&executor, &support.context, 4, &allocator)); // bumped 3→4
  RCCHECK(rclc_executor_add_subscription(&executor, &relative_move_sub, &relative_move_msg,
          &relative_move_callback, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_subscription(&executor, &cmd_vel_sub, &twist_msg, &cmd_vel_callback, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_subscription(&executor, &fsm_sub, &fsm_msg, &fsm_callback, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_timer(&executor, &timer));

  const int timeout_ms = 1000;
  if (rmw_uros_sync_session(timeout_ms)==RMW_RET_OK){ }
}

void loop() {
  processIMU();
  readEncodersAndFuse();
  readIRSensors(); 
  RCSOFTCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10)));

  // ── Ramp constants ─────────────────────────────────────────────────────
  const float ACCEL_STEP = 10.0f;
  const float DECEL_STEP = 9.0f;

  // ── Ramp helper — uses decel rate when slowing/reversing, accel when speeding up
  auto rampToward = [](float current, float target, float accel, float decel) -> float {
    float diff = target - current;
    if (abs(diff) < 0.01f) return target;
    bool decelerating = (target * current < 0) || (abs(target) < abs(current));
    float step = decelerating ? decel : accel;
    if (diff > 0) return current + min(diff,  step);
    else          return current + max(diff, -step);
  };

  // ── Command freshness checks ───────────────────────────────────────────
  bool cmdVelFresh   = (millis() - last_cmd_vel_time < 200);
  bool cmdVelNonZero = (cmd_vx != 0.0f || cmd_vy != 0.0f || cmd_wz != 0.0f);
  if (relativeMoveActive && cmdVelFresh && cmdVelNonZero) {
    relativeMoveActive = false; // cmd_vel preempts a relative move
  }

  // ── ESTOP: ramp down, never instant zero ────────────────────────────────
  if (eStopActive) {
    currentState = ESTOP;
    relativeMoveActive = false;
    current_Vx = rampToward(current_Vx, 0, ACCEL_STEP, DECEL_STEP);
    current_Vy = rampToward(current_Vy, 0, ACCEL_STEP, DECEL_STEP);
    current_Wz = rampToward(current_Wz, 0, ACCEL_STEP, DECEL_STEP);
    Vx = current_Vx; Vy = current_Vy; Wz = current_Wz;
  }

  // ── Relative move in progress ───────────────────────────────────────────
  else if (relativeMoveActive) {
    positionController();
    if (currentState == IDLE) relativeMoveActive = false;
  }

  // ── Active cmd_vel window (teleop or Nav2) ───────────────────────────────
  else if (cmdVelFresh) {

    if (!cmdVelNonZero) {
      // All-zero command (teleop stop key / Nav2 braking command)
      current_Vx = rampToward(current_Vx, 0, ACCEL_STEP, DECEL_STEP);
      current_Vy = rampToward(current_Vy, 0, ACCEL_STEP, DECEL_STEP);
      current_Wz = rampToward(current_Wz, 0, ACCEL_STEP, DECEL_STEP);
      Vx = current_Vx; Vy = current_Vy; Wz = current_Wz;

      // Wait until the deceleration ramp hits absolute zero
      if (current_Vx == 0.0f && current_Vy == 0.0f && current_Wz == 0.0f) {
        if (currentState == NAV2_DRIVE) {
          // Pin position target so robot holds where it stopped
          target_x     = odom_x;
          target_y     = odom_y;
          target_theta = odom_theta;
          integral1 = integral2 = integral3 = integral4 = 0;
          prevErr1  = prevErr2  = prevErr3  = prevErr4  = 0;
          currentState = IDLE;
          
          // Force speeds to exactly 0 for this frame to guarantee a clean stop update
          Vx = 0.0f; Vy = 0.0f; Wz = 0.0f;
        } else {
          // On all following loops, call positionController to hold the target
          positionController();
        }
      }
    }

    else {
      // Non-zero cmd_vel: teleop driving or Nav2 path following
      if (currentState != NAV2_DRIVE) {
        integral1 = integral2 = integral3 = integral4 = 0;
        prevErr1  = prevErr2  = prevErr3  = prevErr4  = 0;
      }
      currentState = NAV2_DRIVE;

      current_Vx = rampToward(current_Vx, cmd_vx, ACCEL_STEP, DECEL_STEP);
      current_Vy = rampToward(current_Vy, cmd_vy, ACCEL_STEP, DECEL_STEP);
      current_Wz = rampToward(current_Wz, cmd_wz, ACCEL_STEP, DECEL_STEP);
      Vx = current_Vx; Vy = current_Vy; Wz = current_Wz;

      // Keep position targets locked to current odom so when cmd_vel stops,
      // the position controller has a sane target to hold — no lurch forward
      target_x     = odom_x;
      target_y     = odom_y;
      target_theta = odom_theta;
    }
  }

  // ── cmd_vel timed out (no packet in 150ms) ──────────────────────────────
  else {
    current_Vx = rampToward(current_Vx, 0, ACCEL_STEP, DECEL_STEP);
    current_Vy = rampToward(current_Vy, 0, ACCEL_STEP, DECEL_STEP);
    current_Wz = rampToward(current_Wz, 0, ACCEL_STEP, DECEL_STEP);
    Vx = current_Vx; Vy = current_Vy; Wz = current_Wz;

    // Wait until the deceleration ramp hits absolute zero
    if (current_Vx == 0.0f && current_Vy == 0.0f && current_Wz == 0.0f) {
      if (currentState == NAV2_DRIVE) {
        target_x     = odom_x;
        target_y     = odom_y;
        target_theta = odom_theta;
        integral1 = integral2 = integral3 = integral4 = 0;
        prevErr1  = prevErr2  = prevErr3  = prevErr4  = 0;
        currentState = IDLE;
        
        // Force speeds to exactly 0 for this frame to guarantee a clean stop update
        Vx = 0.0f; Vy = 0.0f; Wz = 0.0f;
      } else {
        // On all following loops, call positionController to hold the target
        positionController();
      }
    }
  }

  mecanumControl();
  pidCalculation();
  outputMotors();

  updateAsmeServo();
  updateArmSequenceStateMachine();
  updateChassisMacros();
  updateSpearServos();
  moveSpearServo();
  frontLift.update();
  backLift.update();
  updateDownSequence();
  updateLEDs();
  updateBuzzer();
}
#include <stdio.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <nav_msgs/msg/odometry.h>
#include <geometry_msgs/msg/twist.h>
#include <geometry_msgs/msg/vector3.h>
#include <std_msgs/msg/int32.h> 

/* =========================================================
   ================= ODOMETRY TOGGLE =======================
   ========================================================= */
bool USE_DEADWHEELS = true; 
const float STRAFE_SKEW_FACTOR = 0.0; // Tune this if forward movement causes false strafing

/* =========================================================
   ================= HARDWARE CONFIG =======================
   ========================================================= */
Adafruit_PWMServoDriver pca40 = Adafruit_PWMServoDriver(0x40); // Wheel Motors PCA
Adafruit_PWMServoDriver pca60 = Adafruit_PWMServoDriver(0x60); // Mechanism PCA (Servos & DC Motors)

// Wheel Motors (PCA 0x40 Channels)
#define M1A 12 // Front Left
#define M1B 13
#define M2A 14 // Front Right
#define M2B 11
#define M3A 15 // Rear Right
#define M3B 10
#define M4A 4   // Rear Left
#define M4B 9  

// Lifting Motors (PCA 0x40 Channels)
#define M8A 5 // Front Lifting
#define M8B 8
#define M9A 6 // Back Lifting
#define M9B 7

// Auxiliary Mechanisms (PCA 0x60 Channels)
#define M5A 11 
#define M5B 10
#define M6A 8
#define M6B 13

// Hardware Pin Assignments (Direct Teensy Input/Output)
Encoder encM1(7 , 6); 
Encoder encM2(8 , 9);   
Encoder encM3(4 , 5);   
Encoder encM4(11,10);   

Encoder encD1(28, 29); // X (Strafe) 36 37
Encoder encD2(36, 37); // Y (Forward) 28 29

// Encoders (Teensy Pins)
Encoder encFront(3, 2); // 3 2
Encoder encBack(27, 26);    // 27 26

// Teensy Pins for Pneumatics
const int frontPneumatic = 23;
const int backPneumatic  = 22;

#define IR_PIN_1  21   // depan
#define IR_PIN_2  20   // tengah
#define IR_PIN_3  15   // belakang

/* =========================================================
   ================= SERVO CONFIGURATION ===================
   ========================================================= */
#define SERVOMIN   102 
#define SERVOMAX   512 
#define SERVO_FREQ 50 

#define PIN_GRIP 0
#define PIN_ARM_SPEAR 1
#define ASME_SERVO_PIN 4

// Calibration Parameters for ASME-04 Servo
#define ASME_SERVOMIN  102 
#define ASME_SERVOMAX  512 
#define SERVO_PHYSICAL_MAX 300 
#define SOFTWARE_LIMIT_MAX 300

// --- SPEAR MECHANISM CALIBRATION LIMITS ---
const int gripOpen  = 155;
const int gripClose = 53;
const int armUp     = 0;
const int armDown   = 78;

// Initialize current tracking angles to match their physical bootup position
int currentGripAngle = 155; // Matches gripOpen
int currentArmAngle = 0;   // Matches armUp

// Target destinations (the updater engine will smoothly step towards these)
int targetGripAngle = 155;  
int targetArmAngle = 0;    

unsigned long lastBaseServoTime = 0;
const unsigned long SERVO_STEP_DELAY = 15; // Speed control: 15ms per 1-degree increment

int servoState = 0; 
unsigned long servoTimer = 0;

// ASME Non-Blocking State Variables
int currentAsmeAngle = 0;
int targetAsmeAngle = 0;
int currentPulse = 102; 
int targetPulse = 102;
int stepDir = 1;
  
bool isServoMoving = false;          
unsigned long lastServoStepTime = 0;
int customStepDelay = 0; 

// Combination integer: 3-bit bitmask, range 0–7
//   Bit 0 (value 1) = IR1 triggered
//   Bit 1 (value 2) = IR2 triggered
//   Bit 2 (value 4) = IR3 triggered
//   0 = no obstacle on any sensor
//   7 = all three sensors triggered
int irCombination = 0;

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

// Global variables for Python Serial LED Control overrides
int customLedMode = 0;    // 0 = Auto/Chassis state, 1 = Manual override from Python
uint8_t customR = 0;
uint8_t customG = 0;
uint8_t customB = 0;

enum RobotState { IDLE, FORWARD_BACK, STRAFE, TURNING, STABILIZING, ESTOP, NAV2_DRIVE };
RobotState currentState = IDLE;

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

/* =========================================================
   ================= CONSTANTS & GEOMETRY ==================
   ========================================================= */
const float MOTOR_PPR = 7.0;
const float GEAR_RATIO = 19.2;
const float MTICKS_PER_REV = (MOTOR_PPR * 4.0) * GEAR_RATIO;
const float DTICKS_PER_REV = 2000.0; 

float L = 0.21; 
float W = 0.29;
float R = L + W;

float MotorR = 0.0475; 
float DeadR  = 0.03; 

const float MOTOR_SCALE = (2.0 * PI * MotorR) / MTICKS_PER_REV;
const float DEAD_SCALE  = (2.0 * PI * DeadR) / (DTICKS_PER_REV * 4.0);

const float DW_OFFSET_X = -0.07; 
const float DW_OFFSET_Y = -0.03; 
float prev_imu_yaw_rad = 0.0;

const float MAX_RPM = 425.0;
const int MAX_PWM = 3482;
const long IMU_BAUD_RATE = 9600;
float SPEED_LIMIT = 220.0;

// ==============================================================================
// LIFTING SYSTEM CONFIGURATION (Motor + Pneumatic)
// ==============================================================================
const int LIFT_MAX_PWM = 2000; // Renamed to avoid conflicts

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
  }

  void startManual(int speed) {
    encoder->write(0);
    timerStart = millis();
    state = STATE_MANUAL;
    setMotorSpeed(speed);
  }

  void stopManual() {
    setMotorSpeed(0);
    state = STATE_IDLE;
    unsigned long elapsed = millis() - timerStart;
    long currentEnc = encoder->read();
  }

  // --- ENCODER SEQUENCE MODES ---
  void triggerLiftSequence() {
    prepareTarget(liftTarget); // Uses instance-specific target
    state = STATE_SEQ_LIFT_MOVING;
    setPneumatic(false);
  }

  void triggerRetractSequence() {
    setPneumatic(false); 
    sequenceTimer = millis();
    state = STATE_SEQ_RETRACT_WAIT_PNEUMATIC;
  }

  // --- TIME SEQUENCE MODES ---
  void triggerTimeLiftSequence() {
    sequenceTimer = millis();
    state = STATE_SEQ_TIME_LIFT_MOVING;
    setPneumatic(false);
  }

  void triggerTimeRetractSequence() {
    setPneumatic(false);
    sequenceTimer = millis();
    state = STATE_SEQ_TIME_RETRACT_WAIT_PNEUMATIC;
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
        }
        break;

      case STATE_SEQ_LIFT_HOLDING:
        setMotorSpeed(activeHoldingPWM); 
        if (millis() - sequenceTimer >= PNEUMATIC_DELAY) {
          setMotorSpeed(0); 
          state = STATE_IDLE;
        }
        break;

      // ================= RETRACTING (ENCODER) =================
      case STATE_SEQ_RETRACT_WAIT_PNEUMATIC:
        if ((millis() - sequenceTimer >= PNEUMATIC_DELAY) && runPositionController()) {
          prepareTarget(retractTarget); // Uses instance-specific target
          state = STATE_SEQ_RETRACT_MOVING;
        }
        break;

      case STATE_SEQ_RETRACT_MOVING:
        if (runPositionController()) {
          sequenceTimer = millis();
          state = STATE_SEQ_RETRACT_HOLDING;
        }
        break;

      case STATE_SEQ_RETRACT_HOLDING:
        setMotorSpeed(activeHoldingPWM); 
        if (millis() - sequenceTimer >= 2000) {
          setMotorSpeed(0);
          state = STATE_IDLE;
        }
        break;

      // ================= LIFTING (TIME) =================
      case STATE_SEQ_TIME_LIFT_MOVING:
        setMotorSpeed(liftMaxPWM); 
        if (millis() - sequenceTimer >= TIME_SEQUENCE_DURATION) {
          setPneumatic(true); 
          sequenceTimer = millis();
          state = STATE_SEQ_TIME_LIFT_HOLDING; 
        }
        break;

      case STATE_SEQ_TIME_LIFT_HOLDING:
        setMotorSpeed(gravityBasePWM); 
        if (millis() - sequenceTimer >= PNEUMATIC_DELAY) {
          setMotorSpeed(0); 
          state = STATE_IDLE;
        }
        break;

      // ================= RETRACTING (TIME) =================
      case STATE_SEQ_TIME_RETRACT_WAIT_PNEUMATIC:
        if (millis() - sequenceTimer >= PNEUMATIC_DELAY) {
          sequenceTimer = millis();
          state = STATE_SEQ_TIME_RETRACT_MOVING;
        }
        break;

      case STATE_SEQ_TIME_RETRACT_MOVING:
        setMotorSpeed(-liftMaxPWM); 
        if (millis() - sequenceTimer >= TIME_SEQUENCE_DURATION) {
          sequenceTimer = millis();
          state = STATE_SEQ_TIME_RETRACT_HOLDING; 
       }
        break;

      case STATE_SEQ_TIME_RETRACT_HOLDING:
        setMotorSpeed(-gravityBasePWM); 
        if (millis() - sequenceTimer >= PNEUMATIC_DELAY) {
          setMotorSpeed(0);
          state = STATE_IDLE;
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
  "FRONT", M8A, M8B, frontPneumatic, &encFront,
  2300, // Lift max pwm 
  1600, // retract Max pwm
  600,  // Increased Hold PWM to counter weight/slip
  2300, // Specific Front target count
  0     // Front retract target
};

LiftMechanism backLift  = {
  "BACK",  M9A, M9B, backPneumatic,  &encBack,  
  2000, // Lift max pwm
  1800, //retract max pwm
  300,  // Hold PWM
  2350, // Specific Back target count
  0     // Back retract target
};

/* =========================================================
   ================= GLOBAL STATE ==========================
   ========================================================= */
unsigned long lastEncoderTime = 0;
unsigned long last_cmd_vel_time = 0;
const int INTERVAL = 20; 

float prevErr1 = 0, prevErr2 = 0, prevErr3 = 0, prevErr4 = 0;
float integral1 = 0, integral2 = 0, integral3 = 0, integral4 = 0;
float outRpm1 = 0, outRpm2 = 0, outRpm3 = 0, outRpm4 = 0;

long lastPosM1 = 0, lastPosM2 = 0, lastPosM3 = 0, lastPosM4 = 0;
long lastD1 = 0, lastD2 = 0;
float rpmM1 = 0, rpmM2 = 0, rpmM3 = 0, rpmM4 = 0;

float target_x = 0.0, target_y = 0.0, target_theta = 0.0; 
float odom_x = 0.0, odom_y = 0.0, odom_theta = 0.0; 

float Vx = 0, Vy = 0, Wz = 0; 
float current_Vx = 0, current_Vy = 0, current_Wz = 0;
float cmd_vx = 0, cmd_vy = 0, cmd_wz = 0; 

int frontPneumaticState = 0;
int backPneumaticState  = 0;

float w1 = 0, w2 = 0, w3 = 0, w4 = 0; 
// PID Constants for M1 (Front Left)
float Kp1 = 1.15, Ki1 = 0.23, Kd1 = 0.1;
// PID Constants for M2 (Front Right)
float Kp2 = 1.30, Ki2 = 0.75, Kd2 = 0.18;
// PID Constants for M3 (Rear Right)
float Kp3 = 1.15, Ki3 = 0.23, Kd3 = 0.1;
// PID Constants for M4 (Rear Left)
float Kp4 = 1.15, Ki4 = 0.23, Kd4 = 0.1;
//1.8/0.02/0.1

// --- STATE MACHINE CHASSIS MACRO M & N ---
bool runningMacroM = false;
int macroStep = 0;
unsigned long macroTimer = 0;

bool runningMacroN = false;
int macroStepN = 0;
unsigned long macroTimerN = 0;

uint8_t imuBuffer[11];
uint8_t imuIndex = 0;
float imu_yaw_rad = 0.0;
float imu_yaw_deg = 0.0;
float imu_offset_rad = 0.0;
bool is_imu_offset_initialized = false; 

bool eStopActive = false;
bool relativeMoveActive = false;
unsigned long settlingStartTime = 0;

// --- MANUAL CONTROL TIMER VARIABLES (M5 & M6) ---
unsigned long m5ManualStart = 0;
unsigned long m6ManualStart = 0;
bool m5ManualRunning = false;
bool m6ManualRunning = false;

// Auto Sequence Variables (Drivetrain Base Sequences)
int autoSequenceState = 0;
unsigned long autoSequenceTimer = 0;
int downSequenceState = 0;
unsigned long downSequenceTimer = 0;

/* =========================================================
   ================= MICRO-ROS VARIABLES ===================
   ========================================================= */
rcl_publisher_t odom_pub;
rcl_subscription_t cmd_vel_sub;
rcl_subscription_t fsm_sub;
rcl_publisher_t ir_pub;
rcl_subscription_t relative_move_sub;

nav_msgs__msg__Odometry odom_msg;
geometry_msgs__msg__Twist twist_msg;
geometry_msgs__msg__Vector3 relative_move_msg; // x=fwd(m), y=strafe(m), z=turn(rad)
std_msgs__msg__Int32 fsm_msg;
std_msgs__msg__Int32 ir_msg;

rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rcl_timer_t timer;

#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){error_loop();}}
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){}}

void error_loop(){
  while(1){
    fill_solid(leds, NUM_LEDS, CRGB::Red);
    FastLED.show();
    delay(100);
    FastLED.clear();
    FastLED.show();
    delay(100);
  }
}

void set_quaternion(float yaw, double* q) {
  q[0] = cos(yaw * 0.5); 
  q[1] = 0.0;            
  q[2] = 0.0;            
  q[3] = sin(yaw * 0.5); 
}

/* =========================================================
   ================= LOW LEVEL MECHANISMS ==================
   ========================================================= */
void runMotorCW(uint8_t pinA, uint8_t pinB) {
  pca60.setPWM(pinA, 0, MAX_PWM); pca60.setPWM(pinB, 0, 0); 
}

void runMotorCCW(uint8_t pinA, uint8_t pinB) {
  pca60.setPWM(pinA, 0, 0); pca60.setPWM(pinB, 0, MAX_PWM); 
}

void stopMotor(uint8_t pinA, uint8_t pinB) {
  pca60.setPWM(pinA, 0, 0); pca60.setPWM(pinB, 0, 0); 
}

void setServoAngleRaw(uint8_t pin, int angle) {
  uint16_t pulselen = map(angle, 0, SERVO_PHYSICAL_MAX, ASME_SERVOMIN, ASME_SERVOMAX);
  pca60.setPWM(pin, 0, pulselen);
}

void triggerBuzzer(int durationMs) {
  digitalWrite(BUZZER_PIN, HIGH);
  buzzerEndTime = millis() + durationMs;
}

void updateBuzzer() {
  if (millis() > buzzerEndTime) { digitalWrite(BUZZER_PIN, LOW); }
}

void zeroOdometry() {
  eStopActive = false;
  odom_x = 0; odom_y = 0; target_x = 0; target_y = 0; 
  odom_theta = imu_yaw_rad; target_theta = imu_yaw_rad; 
  prev_imu_yaw_rad = imu_yaw_rad;
  runningMacroM = false;
  runningMacroN = false;
  autoSequenceState = 0;
  downSequenceState = 0;
  frontLift.stopManual();
  backLift.stopManual();
  frontLift.prepareTarget(0);
  backLift.prepareTarget(0);
  activeArmState = ARM_IDLE;
  customLedMode = 0;
  stopMotor(M5A, M5B);
  stopMotor(M6A, M6B);
  triggerBuzzer(200); 
}

void commandForward(float distance) {
  // Move distance along the current orientation vector
  target_x = odom_x + distance * cos(odom_theta);
  target_y = odom_y + distance * sin(odom_theta);
  target_theta = odom_theta;
  
  currentState = FORWARD_BACK;
  settlingStartTime = 0;
}

void commandStrafe(float distance) {
  // Move distance perpendicular to the current orientation vector
  target_x = odom_x - distance * sin(odom_theta);
  target_y = odom_y + distance * cos(odom_theta);
  target_theta = odom_theta;
  
  currentState = STRAFE;
  settlingStartTime = 0;
}

void commandTurn(float angle_rad) {
  // Keep position pinned while turning to the new relative heading
  target_x = odom_x;
  target_y = odom_y;
  target_theta = odom_theta + angle_rad;
  
  while (target_theta > PI)  target_theta -= 2.0 * PI;
  while (target_theta < -PI) target_theta += 2.0 * PI;
  
  currentState = TURNING;
  settlingStartTime = 0;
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

/* =========================================================
   ================= SEQUENCES ENGINES =====================
   ========================================================= */
void moveAsmeServoNonBlocking(int targetAngle, int speedOverride = 0) {
  targetAngle = constrain(targetAngle, 0, SOFTWARE_LIMIT_MAX);
  targetAsmeAngle = targetAngle;
  customStepDelay = speedOverride;
  
  // FIXED: Changed to ascending order (ASME_SERVOMIN to ASME_SERVOMAX)
  currentPulse = map(currentAsmeAngle, 0, SERVO_PHYSICAL_MAX, ASME_SERVOMIN, ASME_SERVOMAX);
  targetPulse  = map(targetAsmeAngle, 0, SERVO_PHYSICAL_MAX, ASME_SERVOMIN, ASME_SERVOMAX);
  
  stepDir = (targetPulse > currentPulse) ? 1 : -1;
  isServoMoving = true; 
  
  if (currentPulse == targetPulse) {
    isServoMoving = false; 
  }
}

void updateAsmeServo() {
  if (!isServoMoving) return; 
  
  unsigned long currentTime = millis();
  int tempAngle = map(currentPulse, ASME_SERVOMIN, ASME_SERVOMAX, 0, SERVO_PHYSICAL_MAX);
  
  int stepDelay = (customStepDelay > 0) ? customStepDelay : ((stepDir == 1) ? 18 : ((tempAngle < 120) ? 15 : 12));

  if (currentTime - lastServoStepTime >= (unsigned long)stepDelay) {
    lastServoStepTime = currentTime;
    
    int stepSize = 1; 
    if (targetAsmeAngle == 45) stepSize = 1;
    
    // FIXED: Subtraction used to find remaining distance
    int currentJump = min((int)abs(targetPulse - currentPulse), stepSize);
    
    currentPulse += (stepDir * currentJump);
    pca60.setPWM(ASME_SERVO_PIN, 0, currentPulse);
    
    currentAsmeAngle = map(currentPulse, ASME_SERVOMIN, ASME_SERVOMAX, 0, SERVO_PHYSICAL_MAX);
    
    if (currentPulse == targetPulse) {
      currentAsmeAngle = targetAsmeAngle;
      isServoMoving = false; 
    }
  }
}

void updateSpearServos() {
  if (servoState == 0) return; 

  unsigned long now = millis();
  switch (servoState) {
    case 10:
      moveServo(PIN_GRIP, gripOpen);
      servoState = 11;
      servoTimer = now;
      break;
    case 11:
      if (now - servoTimer > 1000) { 
      moveServo(PIN_ARM_SPEAR, armDown);
      servoState = 0;
      }
    case 20:
      moveServo(PIN_GRIP, gripClose);
      servoTimer = now;
      servoState = 21;
      break;
    case 21:
      if (now - servoTimer > 1000) { 
        moveServo(PIN_ARM_SPEAR, armUp);
        servoState = 0;
      }
      break;
    case 30:
        moveServo(PIN_GRIP, gripOpen);
        servoState = 31;
        servoTimer = now;
      break;
    case 31:
      if (now - servoTimer > 1000) { 
        moveServo(PIN_ARM_SPEAR, armDown);
        servoState = 0;
      }
      break;
    case 40:
      moveServo(PIN_ARM_SPEAR, armUp);
      servoState = 0; 
      break;
    case 90:
      {
        int tempGrip = constrain(currentGripAngle + 3, 0, 180);
        int tempArm = constrain(currentArmAngle + 3, 0, 180);
        pca60.setPWM(PIN_GRIP, 0, map(tempGrip, 0, 180, SERVOMIN, SERVOMAX));
        pca60.setPWM(PIN_ARM_SPEAR, 0, map(tempArm, 0, 180, SERVOMIN, SERVOMAX));
      }
      servoTimer = now; servoState = 91;
      break;
    case 91:
      if (now - servoTimer > 150) {
        moveServo(PIN_GRIP, currentGripAngle); 
        moveServo(PIN_ARM_SPEAR, currentArmAngle); 
        servoState = 0;
      }
      break;
  }
}

void updateArmSequenceStateMachine() {
  if (activeArmState ==ARM_IDLE) return;
  unsigned long now = millis();

  switch (activeArmState) {
    // ==========================================
    // SEQUENCE 1: Grab Put Up
    // ==========================================
    case STATE_S1_START:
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
        activeArmState = ARM_IDLE; 
      }
      break;

    // ==========================================
    // SEQUENCE 2: Arm Down Without Box
    // ==========================================
    case STATE_S2_START:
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
        activeArmState = ARM_IDLE; 
      }
      break;

    // ==========================================
    // SEQUENCE 3: Grab Box on Robot
    // ==========================================
    case STATE_S3_START:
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
        activeArmState = ARM_IDLE; 
      }
      break;

    // ==========================================
    // SEQUENCE 4: Place Box from up
    // ==========================================
    case STATE_S4_START:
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
        activeArmState = ARM_IDLE;
      }
      break;

    // ==========================================
    // SEQUENCE 5: Grab Box Only
    // ==========================================
    case STATE_S5_START:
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
        activeArmState = ARM_IDLE;
      }
      break;

    // ==========================================
    // SEQUENCE 6: Prepare Box From Down
    // ==========================================
    case STATE_S6_START:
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
        activeArmState = ARM_IDLE;
      }
      break;

    default: activeArmState = ARM_IDLE; break;
  }
}

void updateDownSequence() {
  if (downSequenceState == 0 || eStopActive) return;

  switch (downSequenceState) {

    // ── STEP 1: Approach position ─────────────────────────────────────
    case 1:
      startRelativeMove(0.40, 0.0, 0.0);
      downSequenceState = 2;
      break;

    // ── STEP 2: Wait arrival → trigger FRONT lift ────────────────────
    case 2:
      if (currentState == IDLE) {
        frontLift.triggerLiftSequence();
        USE_DEADWHEELS    = false;
        downSequenceTimer = millis();
        downSequenceState = 3;
      }
      break;

    // ── STEP 3: Wait lift → move forward ────────────────────────────
    case 3:
      if (millis() - downSequenceTimer >= 1600) {
        startRelativeMove(0.50, 0.0, 0.0);
        downSequenceState = 4;
      }
      break;

    // ── STEP 4: Wait arrival → trigger BACK lift ────────────────────
    case 4:
      if (currentState == IDLE) {
        backLift.triggerLiftSequence();
        downSequenceTimer = millis();
        downSequenceState = 5;
      }
      break;

    // ── STEP 5: Wait lift → move forward ────────────────────────────
    case 5:
      if (millis() - downSequenceTimer >= 1600) {
        startRelativeMove(0.30, 0.0, 0.0);
        downSequenceState = 6;
      }
      break;

    // ── STEP 6: Wait arrival → retract FRONT ────────────────────────
    case 6:
      if (currentState == IDLE) {
        frontLift.triggerRetractSequence();
        backLift.triggerRetractSequence();
        downSequenceTimer = millis();
        downSequenceState = 7;
      }
      break;

    // ── STEP 7: Wait retract → retract BACK ─────────────────────────
    case 7:
      if (millis() - downSequenceTimer >= 1600) {
        USE_DEADWHEELS    = true;
        triggerBuzzer(300);
        downSequenceState = 0;
      }
      break;
  }
}

/* =========================================================
   ================= MICRO-ROS CALLBACKS ===================
   ========================================================= */
// cmd_vel_callback — swap x/y mapping to match new Vx=forward, Vy=strafe
void cmd_vel_callback(const void * msgin) {
  const geometry_msgs__msg__Twist * msg = (const geometry_msgs__msg__Twist *)msgin;
  cmd_vx =  msg->linear.x * 100.0;  // +x → forward
  cmd_vy =  -msg->linear.y * 100.0;  // +y → strafe right
  cmd_wz =  msg->angular.z * 100.0;
  last_cmd_vel_time = millis();
}

void relative_move_callback(const void * msgin) {
  const geometry_msgs__msg__Vector3 * msg = (const geometry_msgs__msg__Vector3 *)msgin;
  if (eStopActive) return;

  bool cmdVelFresh   = (millis() - last_cmd_vel_time < 150);
  bool cmdVelNonZero = (cmd_vx != 0.0f || cmd_vy != 0.0f || cmd_wz != 0.0f);
  if (cmdVelFresh && cmdVelNonZero) {
    return;
  }

  relativeMoveActive = true;
  startRelativeMove((float)msg->x, (float)msg->y, (float)msg->z);
}

void fsm_callback(const void * msgin) {
  const std_msgs__msg__Int32 * msg = (const std_msgs__msg__Int32 *)msgin;
  int cmd = msg->data;
  
  switch (cmd) {
    // --- PNEUMATICS CONTROL ---
    case 10: 
      digitalWrite(frontPneumatic, HIGH); 
      break; 
    case 11: 
      digitalWrite(frontPneumatic, LOW);  
      break; 
    case 12: 
      digitalWrite(backPneumatic, HIGH);  
      break; 
    case 13: 
      digitalWrite(backPneumatic, LOW);   
      break; 
    case 14: 
      digitalWrite(frontPneumatic, HIGH); 
      digitalWrite(backPneumatic, HIGH); 
      break; 
    case 15: 
      digitalWrite(frontPneumatic, LOW);  
      digitalWrite(backPneumatic, LOW);  
      break; 
    
    // --- BASE SERVO ROUTINES ---
    case 30: 
      if (servoState == 0) servoState = 10; 
      break; 
    case 31: 
      if (servoState == 0) servoState = 20; 
      break; 
    case 32: 
      if (servoState == 0) servoState = 30; 
      break; 
    case 33: 
      if (servoState == 0) servoState = 40; 
      break; 
    case 34: 
      if (servoState == 0) servoState = 90; 
      break;
    
    // --- AUTONOMOUS DRIVE SEQUENCE ---
    case 40: 
      if (currentState == IDLE && !runningMacroN) {
        runningMacroN = true;
        macroStepN = 1;
      }
      break; 
    case 41: 
      if (!eStopActive && downSequenceState == 0) downSequenceState = 1;
      break;
    // --- MECHANISMS SEQUENCES EXECUTION ---
    case 51: 
      if (activeArmState == ARM_IDLE) { activeArmState = STATE_S1_START; isArmDelayPhase = false; } 
      break;
    case 52: 
      if (activeArmState == ARM_IDLE) { activeArmState = STATE_S2_START; isArmDelayPhase = false; } 
      break;
    case 53: 
      if (activeArmState == ARM_IDLE) { activeArmState = STATE_S3_START; isArmDelayPhase = false; } 
      break;
    case 54: 
      if (activeArmState == ARM_IDLE) { activeArmState = STATE_S4_START; isArmDelayPhase = false; } 
      break;
    case 55: 
      if (activeArmState == ARM_IDLE) { activeArmState = STATE_S5_START; isArmDelayPhase = false; } 
      break;
    case 56: 
      if (activeArmState == ARM_IDLE) { activeArmState = STATE_S6_START; isArmDelayPhase = false; } 
      break;
    
    // --- MECHANISM MANUAL MOTOR CONTROLS ---
    case 60: 
      stopMotor(M5A, M5B);   
      break;
    case 61: 
      runMotorCW(M5A, M5B);  
      break;
    case 62: 
      runMotorCCW(M5A, M5B); 
      break;
    case 70: 
      stopMotor(M6A, M6B);   
      break;
    case 71: 
      runMotorCW(M6A, M6B);  
      break;
    case 72: 
      runMotorCCW(M6A, M6B); 
      break;
    
    // --- LIFT SYSTEM (ENCODER/SEQUENCE DRIVEN) ---
    case 100: 
      frontLift.triggerLiftSequence(); 
      break;
    case 101: 
      backLift.triggerLiftSequence(); 
      break;
    case 102: 
      frontLift.triggerRetractSequence(); 
      break;
    case 103: 
      backLift.triggerRetractSequence(); 
      break;
    case 104: 
      frontLift.triggerLiftSequence(); 
      backLift.triggerLiftSequence(); 
      break;
    case 105: 
      frontLift.triggerRetractSequence(); 
      backLift.triggerRetractSequence(); 
      break;

    // --- LIFT SYSTEM (TIME-BASED) ---
    case 110: 
      frontLift.triggerTimeLiftSequence(); 
      break;
    case 111: 
      backLift.triggerTimeLiftSequence(); 
      break;
    case 112: 
      frontLift.triggerTimeRetractSequence(); 
      break;
    case 113: 
      backLift.triggerTimeRetractSequence(); 
      break;
    case 114: 
      frontLift.triggerTimeLiftSequence(); 
      backLift.triggerTimeLiftSequence(); 
      break;
    case 115: 
      frontLift.triggerTimeRetractSequence(); 
      backLift.triggerTimeRetractSequence(); 
      break;

    // --- CHASSIS MACROS M & N ---
    case 201:
      if (currentState == IDLE && !runningMacroM) {
        runningMacroM = true;
        macroStep = 1;
      }
      break;
    case 202:
      if (currentState == IDLE && !runningMacroN) {
        runningMacroN = true;
        macroStepN = 1;
      }
      break;


    // --- MANUAL LIFT OVERRIDES ---
    case 4001: 
      frontLift.startManual(LIFT_MAX_PWM); 
      break;
    case 4002: 
      frontLift.startManual(-LIFT_MAX_PWM); 
      break;
    case 4000: 
      frontLift.stopManual(); 
      break;
    case 4011: 
      backLift.startManual(LIFT_MAX_PWM); 
      break;
    case 4012: 
      backLift.startManual(-LIFT_MAX_PWM); 
      break;
    case 4010: 
      backLift.stopManual(); 
      break;
    
    // --- MANUAL PNEUMATIC OVERRIDES ---
    case 4021: 
      frontLift.setPneumatic(true); 
      break;
    case 4020: 
      frontLift.setPneumatic(false); 
      break;
    case 4031: 
      backLift.setPneumatic(true); 
      break;
    case 4030: 
      backLift.setPneumatic(false); 
      break;
    
    case 98: 
      zeroOdometry(); 
      break; 
    
    // --- SYSTEM EMERGENCY STOP ---
    case 99:{ 
          eStopActive = !eStopActive;
          runningMacroM = 0;
          runningMacroN = 0;
          autoSequenceState = 0;
          downSequenceState = 0;
          frontLift.stopManual();
          backLift.stopManual();
          frontLift.prepareTarget(0);
          backLift.prepareTarget(0);
          activeArmState = ARM_IDLE;
          customLedMode = 0;
          stopMotor(M5A, M5B);
          stopMotor(M6A, M6B);
          target_x = odom_x;
          target_y = odom_y;
          target_theta = odom_theta;
          triggerBuzzer(600);
      }
      break;

    // --- RANGE PASSTHROUGH & DEFAULT ACTIONS ---
    default:
      // Dynamic ASME Servo Multi-parameter Range Passing
      if (cmd >= 1000 && cmd <= 1300) { 
        moveAsmeServoNonBlocking(cmd - 1000); 
      } 
      if (cmd >= 3000 && cmd <= 3300) { 
        moveServo(PIN_ARM_SPEAR, cmd - 3000); 
      } 
      else if (cmd >= 3500 && cmd <= 3800) {
        moveServo(PIN_GRIP, cmd - 3500); 
      }
      break;
  }
  
  // Triggers feedback buzzer for every executed command code
  triggerBuzzer(50);
}

void timer_callback(rcl_timer_t * timer, int64_t last_call_time) {
  RCLC_UNUSED(last_call_time);
  if (timer != NULL) {
    int64_t time_ns = rmw_uros_epoch_nanos();
    odom_msg.header.stamp.sec = time_ns / 1000000000LL;
    odom_msg.header.stamp.nanosec = time_ns % 1000000000LL;
    
    odom_msg.pose.pose.position.x = odom_x;
    odom_msg.pose.pose.position.y = odom_y;
    odom_msg.pose.pose.position.z = 0.0;
    
    double q[4];
    set_quaternion(odom_theta, q);
    odom_msg.pose.pose.orientation.w = q[0];
    odom_msg.pose.pose.orientation.x = q[1];
    odom_msg.pose.pose.orientation.y = q[2];
    odom_msg.pose.pose.orientation.z = q[3];

    odom_msg.twist.twist.linear.x = current_Vx / 100.0;
    odom_msg.twist.twist.linear.y = current_Vy / 100.0;
    odom_msg.twist.twist.angular.z = current_Wz / 100.0;

    RCSOFTCHECK(rcl_publish(&odom_pub, &odom_msg, NULL));
  }
}

void readIRSensors() {
  // KY-032 is active LOW: LOW = obstacle detected, HIGH = clear
  // Invert with ! so bit = 1 means obstacle present (more intuitive)
  bool ir1 = !digitalRead(IR_PIN_1);
  bool ir2 = !digitalRead(IR_PIN_2);
  bool ir3 = !digitalRead(IR_PIN_3);

  irCombination = (ir3 << 2) | (ir2 << 1) | ir1;

  // Publish over microROS
  ir_msg.data = irCombination;
  RCSOFTCHECK(rcl_publish(&ir_pub, &ir_msg, NULL));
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
    else if (currentState == NAV2_DRIVE) {
      uint8_t wave = beatsin8(40, 50, 255);
      fill_solid(leds, NUM_LEDS, CHSV(160, 255, wave)); 
    }
    else if (currentState == IDLE) {
      uint8_t breath = beatsin8(20, 60, 255); 
      fill_solid(leds, NUM_LEDS, CHSV(96, 255, breath)); 
    } 
    else if (currentState == FORWARD_BACK) {
      fill_solid(leds, NUM_LEDS, CRGB::Blue); 
    }
    else if (currentState == STRAFE) {
      fill_solid(leds, NUM_LEDS, CRGB::Yellow); 
    }
    else if (currentState == TURNING) {
      fill_solid(leds, NUM_LEDS, CRGB::Purple); 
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
          imu_yaw_deg = (yaw_raw / 32768.0f) * 180.0f;
          float raw_yaw_rad = imu_yaw_deg * (PI / 180.0f);

          if (!is_imu_offset_initialized) {
            imu_offset_rad = raw_yaw_rad;
            is_imu_offset_initialized = true;
          }

          float relative_yaw = raw_yaw_rad - imu_offset_rad;
          while (relative_yaw >  PI) relative_yaw -= 2.0 * PI;
          while (relative_yaw < -PI) relative_yaw += 2.0 * PI;

          imu_yaw_rad = relative_yaw; 
        }
      }
    }        
  }
}
        
void readEncodersAndFuse() {
  unsigned long currentTime = millis();
  unsigned long deltaTime = currentTime - lastEncoderTime;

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

    odom_theta = imu_yaw_rad; 
    float dTheta = odom_theta - prev_imu_yaw_rad;
    while (dTheta >  PI) dTheta -= 2.0 * PI;
    while (dTheta < -PI) dTheta += 2.0 * PI;
    prev_imu_yaw_rad = odom_theta;

    float dX_forward = 0.0;
    float dY_left = 0.0;

    bool pneumaticsDeployed = digitalRead(frontPneumatic) || digitalRead(backPneumatic);

    if (USE_DEADWHEELS && !pneumaticsDeployed) {
      float rawStrafe  = dd1 * DEAD_SCALE; 
      float rawForward = dd2 * DEAD_SCALE; 

      rawStrafe -= (rawForward * STRAFE_SKEW_FACTOR);
      dX_forward = rawForward - (dTheta * DW_OFFSET_Y); 
      dY_left    = -(rawStrafe - (dTheta * DW_OFFSET_X)); 
    } 
    else {
      float dist_FL = dm1 * MOTOR_SCALE; float dist_FR = dm2 * MOTOR_SCALE;
      float dist_RR = dm3 * MOTOR_SCALE; float dist_RL = dm4 * MOTOR_SCALE;
      
      dX_forward = ( dist_FL + dist_FR + dist_RL + dist_RR) / 4.0;
      dY_left    = -( dist_FL - dist_FR - dist_RL + dist_RR) / 4.0;
    }

    odom_x += dX_forward * cos(odom_theta) - dY_left * sin(odom_theta);
    odom_y += dX_forward * sin(odom_theta) + dY_left * cos(odom_theta);
    
    lastEncoderTime = currentTime;
  }
}

// Function to start a relative positional move
void startRelativeMove(float fwd_delta, float strf_delta, float turn_delta) {
  relativeMoveActive = true;
  // 2D Rotation Matrix: Transforms local robot displacements into world coordinates
  float delta_x_world = fwd_delta * cos(odom_theta) - strf_delta * sin(odom_theta);
  float delta_y_world = fwd_delta * sin(odom_theta) + strf_delta * cos(odom_theta);
  
  // Set absolute targets relative to current real-time odometry values
  target_x = odom_x + delta_x_world;
  target_y = odom_y + delta_y_world;
  target_theta = odom_theta + turn_delta;
  
  // Normalize target heading to keep it within [-PI, PI]
  while (target_theta > PI)  target_theta -= 2.0 * PI;
  while (target_theta < -PI) target_theta += 2.0 * PI;
  
  // Reset settling timer to let the position controller guide the chassis
  settlingStartTime = 0;
  
  // Determine dominant state for telemetry and LED feedback indicators
  if (abs(turn_delta) > 0.05) {
    currentState = TURNING;
  } else if (abs(strf_delta) > abs(fwd_delta)) {
    currentState = STRAFE;
  } else {
    currentState = FORWARD_BACK;
  }
}

// Function to process Chassis Macros continuously
void updateChassisMacros() {
  if(!runningMacroM && !runningMacroN) return;
  if (runningMacroM) {
  switch (macroStep) {
    case 1: 
      startRelativeMove(0, 0, 0);
      moveServo(PIN_ARM_SPEAR, armDown);
      macroTimer = millis();
      macroStep = 2;
      break;

     case 2:
        // Beri jeda waktu fisik (misal: 600ms) agar lengan benar-benar turun
        if (millis() - macroTimer > 600) {
        startRelativeMove(-0.70, -1.20, 0.0);
        macroStep = 3;
        }
        break; 
        case 3:
          if (currentState == IDLE) {
            startRelativeMove(-.20, 0.0, 0.0);
            macroStep = 4;
            return;
          }
          break;
        case 4:
          if (currentState == IDLE) {
            startRelativeMove(0.0, -0.03, 0.0);
            macroStep = 5;
            return;
          }
          break;
        case 5: 
          if (currentState == IDLE) {
            startRelativeMove(0.0, 0.0, 0);  
            moveServo(PIN_GRIP, gripClose);
            macroTimer = millis(); 
            macroStep = 6;
          }
          break;
        case 6: 
          if (millis() - macroTimer > 500) { 
            startRelativeMove(0, 0, 0);
            moveServo(PIN_ARM_SPEAR, armUp);
            macroTimer = millis();
            macroStep = 7;
          }
          break;
        case 7: 
          if (millis() - macroTimer > 600) {
            startRelativeMove(0.5, 0.0, 0.0); 
            macroStep = 8;
          }
          break;
        case 8: 
          if (currentState == IDLE) {
            if (macroTimer == 0){ macroTimer = millis();}
            else if (millis() - macroTimer > 1000) { 
              startRelativeMove(0.0, 0.0, 180.0 * (PI / 180.0));
              macroStep = 9;
            }
          } else {
            macroTimer = 0;
          }
          break;

        case 9: 
          if (currentState == IDLE) {
            triggerBuzzer(300); 
            runningMacroM = false; 
            macroStep = 0;
          }
          break;
      }
    }

  if (runningMacroN) {
    switch (macroStepN) {
    case 1: 
      frontLift.triggerLiftSequence();
      backLift.triggerLiftSequence();
      USE_DEADWHEELS = false; 
      macroTimerN = millis();
      macroStepN = 2;
      break;
    case 2:
      if (millis() - macroTimerN >= 1600) {
        startRelativeMove(0.45, 0.0, 0.0);
        macroStepN = 3;
      }
      break;
    case 3:
      if (currentState == IDLE) {
        frontLift.triggerRetractSequence();
        macroTimerN = millis(); 
        macroStepN = 4;
      }
      break;
    case 4:
      if (millis() - macroTimerN >= 1600) {
        startRelativeMove(0.44, 0.0, 0.0);
        macroStepN = 5;
      }
      break;
    case 5:
      if (currentState == IDLE) {
        backLift.triggerRetractSequence();
        macroTimerN = millis(); 
        macroStepN = 6;
      }
      break;
    case 6:
      if (millis() - macroTimerN >= 1600) {
        startRelativeMove(0.20, 0.0, 0.0);
        macroStepN = 7;
      }
      break;
    case 7:
      if (currentState == IDLE) {
        triggerBuzzer(300); 
        runningMacroN = false; 
        USE_DEADWHEELS = true;
        macroStepN = 0;
      }
      break;
    }
  }
}

/* =========================================================
   ============== SMOOTH TRAPEZOIDAL PID ===================
   ========================================================= */
void positionController() {
  if (eStopActive) {
    Vx = 0; Vy = 0; Wz = 0;
    current_Vx = 0; current_Vy = 0; current_Wz = 0;
    currentState = ESTOP;
    return;
  }

  float errX     = target_x - odom_x;
  float errY     = target_y - odom_y;
  float errTheta = target_theta - odom_theta;
  while (errTheta >  PI) errTheta -= 2.0 * PI;
  while (errTheta < -PI) errTheta += 2.0 * PI;

  // Rotate world-frame errors into robot body frame
  float err_local_fwd    =  errX * cos(odom_theta) + errY * sin(odom_theta);
  float err_local_strafe = -errX * sin(odom_theta) + errY * cos(odom_theta);

  float Kp_forward = 100.0;
  float Kp_strafe  = 130.0;
  float Kp_ang     = 140.0;

  // Vx = forward, Vy = strafe — matches mecanumControl convention
  float target_Vx = err_local_fwd    * Kp_forward;
  float target_Vy = err_local_strafe * Kp_strafe;
  float target_Wz = errTheta * Kp_ang;

  float distanceErr = sqrt((errX * errX) + (errY * errY));

  float DECEL_FACTOR = 350.0;
  float dist_speed_limit    = sqrt(2.0 * DECEL_FACTOR * distanceErr);
  float dynamic_speed_limit = min(SPEED_LIMIT, max(15.0f, dist_speed_limit));

  float target_mag = sqrt(target_Vx * target_Vx + target_Vy * target_Vy);
  if (target_mag > dynamic_speed_limit) {
    target_Vx = (target_Vx / target_mag) * dynamic_speed_limit;
    target_Vy = (target_Vy / target_mag) * dynamic_speed_limit;
  }
  target_Wz = constrain(target_Wz, -dynamic_speed_limit, dynamic_speed_limit);

  if (distanceErr < 0.01 && abs(errTheta) < (0.9 * (PI / 180.0))) {
    currentState = IDLE;
    target_Vx = 0; target_Vy = 0; target_Wz = 0;
    settlingStartTime = 0;
  }
  else if (distanceErr < 0.015 && abs(errTheta) < (1.5 * (PI / 180.0))) {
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
    if (abs(errTheta) > (2.0 * (PI / 180.0)) &&
        abs(target_Wz) > abs(target_Vx) &&
        abs(target_Wz) > abs(target_Vy)) {
      currentState = TURNING;
    }
    // Vy is now strafe, so STRAFE when Vy dominates
    else if (abs(target_Vy) > abs(target_Vx)) currentState = STRAFE;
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
  float vx = Vx / 100.0;  // forward (+vx = forward)
  float vy = Vy / 100.0;  // strafe  (+vy = left)
  float wz = Wz / 100.0;  // turn    (+wz = CCW)
  float A = L + W;

  // Sign inversion on vy forces +vy to push the chassis leftward
  w1 = (vx - vy - A*wz);  // FL
  w2 = (vx + vy + A*wz);  // FR
  w3 = (vx - vy + A*wz);  // RR
  w4 = (vx + vy - A*wz);  // RL

  float maxVal = max(max(abs(w1), abs(w2)), max(abs(w3), abs(w4)));
  if (maxVal > 1.0) { w1 /= maxVal; w2 /= maxVal; w3 /= maxVal; w4 /= maxVal; }
  w1 *= MAX_RPM; w2 *= MAX_RPM; w3 *= MAX_RPM; w4 *= MAX_RPM;
}

void pidCalculation() {
  float dt = INTERVAL / 1000.0;
  
  // Updated lambda function signature to receive unique PID values
  auto calc = [&](float target, float current, float &prevErr, float &integral, float &pwmOut, float kp, float ki, float kd) {
    if (target == 0) {
      pwmOut = 0; 
      integral = 0; 
      prevErr = 0; 
      return;
    }
    float err = target - current;
    integral += err * dt;
    integral = constrain(integral, -1200, 1200); 
    float derivative = (err - prevErr) / dt;
    
    // Uses the passed distinct parameters
    pwmOut = target + (kp * err) + (ki * integral) + (kd * derivative);
    prevErr = err;
    pwmOut = constrain(pwmOut, -MAX_RPM, MAX_RPM);
  };

  // Pass individual PID constants down to each respective wheel loop
  calc(w1, rpmM1, prevErr1, integral1, outRpm1, Kp1, Ki1, Kd1);
  calc(w2, rpmM2, prevErr2, integral2, outRpm2, Kp2, Ki2, Kd2);
  calc(w3, rpmM3, prevErr3, integral3, outRpm3, Kp3, Ki3, Kd3); 
  calc(w4, rpmM4, prevErr4, integral4, outRpm4, Kp4, Ki4, Kd4);
}

int rpmToPWM(float rpm) { 
  if (abs(rpm) < 1.0) return 0; 
  int pwm = (abs(rpm) * MAX_PWM) / MAX_RPM; 
  int MIN_FRICTION_PWM = 125; 
  if (pwm > 0 && pwm < MIN_FRICTION_PWM) pwm = MIN_FRICTION_PWM;
  return constrain(pwm, 0, MAX_PWM);
}

void driveMotor(uint8_t chA, uint8_t chB, float rpm) {
  int pwm = rpmToPWM(rpm);
  if (rpm > 0)      { pca40.setPWM(chA, 0, pwm); pca40.setPWM(chB, 0, 0); } 
  else if (rpm < 0) { pca40.setPWM(chA, 0, 0);   pca40.setPWM(chB, 0, pwm); } 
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
   ================= SETUP & MAIN LOOP =====================
   ========================================================= */
void setup() {
  delay(2000);
  set_microros_transports(); 

  unsigned long serialWait = millis();
  while (!Serial && (millis() - serialWait < 3000)) { 
    delay(10); 
  }
  delay(500); 

  Serial6.begin(IMU_BAUD_RATE); 
  Wire.begin(); Wire.setClock(400000); 

  FastLED.addLeds<LED_TYPE, LED_PIN, COLOR_ORDER>(leds, NUM_LEDS).setCorrection(TypicalLEDStrip);
  FastLED.setMaxPowerInVoltsAndMilliamps(5, 500); 
  FastLED.setBrightness(BRIGHTNESS); 
  FastLED.clear(); FastLED.show();

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  // IR Sensors
  pinMode(IR_PIN_1, INPUT);
  pinMode(IR_PIN_2, INPUT);
  pinMode(IR_PIN_3, INPUT);

  pca40.begin(); pca40.setPWMFreq(1600);
  
  pca60.begin();
  pca60.setOscillatorFrequency(27000000); 
  pca60.setPWMFreq(SERVO_FREQ);  
  
  // Base Servo Initialization
  int pulseGrip = map(currentGripAngle, 0, 180, SERVOMIN, SERVOMAX);
  pca60.setPWM(PIN_GRIP, 0, pulseGrip);
  int pulseArm = map(currentArmAngle, 0, 180, SERVOMIN, SERVOMAX);
  pca60.setPWM(PIN_ARM_SPEAR, 0, pulseArm);

  // ASME Servo Initialization
  setServoAngleRaw(ASME_SERVO_PIN, currentAsmeAngle);
  
  frontLift.init();
  backLift.init();

  // Aux DC Motors Safe Mode Initialization
  stopMotor(M5A, M5B);
  stopMotor(M6A, M6B);
  

  pinMode(frontPneumatic, OUTPUT); pinMode(backPneumatic, OUTPUT);
  digitalWrite(frontPneumatic, LOW); digitalWrite(backPneumatic, LOW);

  unsigned long bootWait = millis();
  while(millis() - bootWait < 1500) { processIMU(); }
  odom_theta = imu_yaw_rad; target_theta = imu_yaw_rad; 
  prev_imu_yaw_rad = imu_yaw_rad; 
  triggerBuzzer(100); 

  while (rmw_uros_ping_agent(100, 1) != RCL_RET_OK) {
    fill_solid(leds, NUM_LEDS, CRGB::Blue);
    FastLED.show();
    delay(100);
    FastLED.clear();
    FastLED.show();
    delay(100);
  }
  rmw_uros_sync_session(1000);
  fill_solid(leds, NUM_LEDS, CRGB::Green);
  FastLED.show();
  delay(500);

  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "teensy_base_node", "", &support));

  RCCHECK(rclc_publisher_init_default(&odom_pub, &node, 
          ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "/teensy_odom_raw"));
  RCCHECK(rclc_publisher_init_default(&ir_pub, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32),"/ir_sensors"));
  RCCHECK(rclc_subscription_init_default(&cmd_vel_sub, &node, 
          ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "/cmd_vel"));
  RCCHECK(rclc_subscription_init_default(&fsm_sub, &node, 
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32), "/fsm_command"));
  RCCHECK(rclc_subscription_init_default(&relative_move_sub, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Vector3), "/relative_move"));

  RCCHECK(rclc_timer_init_default(&timer, &support, RCL_MS_TO_NS(20), timer_callback));
  
  odom_msg.header.frame_id.data = (char * ) "odom";
  odom_msg.header.frame_id.size = strlen(odom_msg.header.frame_id.data);
  odom_msg.header.frame_id.capacity = odom_msg.header.frame_id.size + 1;

  odom_msg.child_frame_id.data = (char * ) "base_link";
  odom_msg.child_frame_id.size = strlen(odom_msg.child_frame_id.data);
  odom_msg.child_frame_id.capacity = odom_msg.child_frame_id.size + 1;
  
  RCCHECK(rclc_executor_init(&executor, &support.context, 4, &allocator)); // bumped 3→4
  RCCHECK(rclc_executor_add_subscription(&executor, &relative_move_sub, &relative_move_msg,
          &relative_move_callback, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_subscription(&executor, &cmd_vel_sub, &twist_msg, &cmd_vel_callback, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_subscription(&executor, &fsm_sub, &fsm_msg, &fsm_callback, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_timer(&executor, &timer));

  const int timeout_ms = 1000;
  if (rmw_uros_sync_session(timeout_ms)==RMW_RET_OK){ }
}

void loop() {
  processIMU();
  readEncodersAndFuse();
  readIRSensors(); 
  RCSOFTCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10)));

  // ── Ramp constants ─────────────────────────────────────────────────────
  // ACCEL_STEP: high enough that Nav2's own acc_lim_x is never throttled.
  // At 100 Hz loop + Nav2 acc_lim_x=0.5 m/s², Nav2 changes cmd at ~50 units/s.
  // ACCEL_STEP=10 allows 1000 units/s — 20x faster → Nav2 passes through freely.
  // Teleop 0→100 jump still takes 100/10 = 10 ticks (~100ms) → safe for hardware.
  const float ACCEL_STEP = 10.0f;

  // DECEL_STEP: controls how quickly motors slow. This is the motor-driver
  // protection value. Too large = back-EMF spike. Too small = robot coasts too far.
  // 8.0 at 100Hz = 220/8 ≈ 28 ticks = ~280ms stop from full speed.
  const float DECEL_STEP = 8.0f;

  // ── Ramp helper — uses decel rate when slowing/reversing, accel when speeding up
  auto rampToward = [](float current, float target, float accel, float decel) -> float {
    float diff = target - current;
    if (abs(diff) < 0.01f) return target;
    // Decelerating when: target has opposite sign, or target magnitude is smaller
    bool decelerating = (target * current < 0) || (abs(target) < abs(current));
    float step = decelerating ? decel : accel;
    if (diff > 0) return current + min(diff,  step);
    else          return current + max(diff, -step);
  };

  // ── ESTOP: ramp down, never instant zero ────────────────────────────────
bool cmdVelFresh   = (millis() - last_cmd_vel_time < 150);
  bool cmdVelNonZero = (cmd_vx != 0.0f || cmd_vy != 0.0f || cmd_wz != 0.0f);
  if (relativeMoveActive && cmdVelFresh && cmdVelNonZero) {
    relativeMoveActive = false; // cmd_vel preempts a relative move
  }

  // ── ESTOP: ramp down, never instant zero ────────────────────────────────
  if (eStopActive) {
    currentState = ESTOP;
    relativeMoveActive = false;
    current_Vx = rampToward(current_Vx, 0, ACCEL_STEP, DECEL_STEP);
    current_Vy = rampToward(current_Vy, 0, ACCEL_STEP, DECEL_STEP);
    current_Wz = rampToward(current_Wz, 0, ACCEL_STEP, DECEL_STEP);
    Vx = current_Vx; Vy = current_Vy; Wz = current_Wz;
  }

  // ── Relative move in progress ───────────────────────────────────────────
  else if (relativeMoveActive) {
    positionController();
    if (currentState == IDLE) relativeMoveActive = false;
  }

  // ── Active cmd_vel window (teleop or Nav2) ───────────────────────────────
  else if (cmdVelFresh) {

    if (!cmdVelNonZero) {
      // All-zero command (teleop stop key / Nav2 braking command)
      // Ramp to zero first — only hand to positionController when fully stopped
      current_Vx = rampToward(current_Vx, 0, ACCEL_STEP, DECEL_STEP);
      current_Vy = rampToward(current_Vy, 0, ACCEL_STEP, DECEL_STEP);
      current_Wz = rampToward(current_Wz, 0, ACCEL_STEP, DECEL_STEP);
      Vx = current_Vx; Vy = current_Vy; Wz = current_Wz;

      if (abs(current_Vx) < 1.0f && abs(current_Vy) < 1.0f && abs(current_Wz) < 1.0f) {
        if (currentState == NAV2_DRIVE) {
          // Pin position target so robot holds where it stopped
          target_x     = odom_x;
          target_y     = odom_y;
          target_theta = odom_theta;
          integral1 = integral2 = integral3 = integral4 = 0;
          prevErr1  = prevErr2  = prevErr3  = prevErr4  = 0;
        }
        positionController();
      }
    }

    else {
      // Non-zero cmd_vel: teleop driving or Nav2 path following
      if (currentState != NAV2_DRIVE) {
        // Entering NAV2_DRIVE from position control.
        // Do NOT zero current_Vx here — let rampToward pick up from wherever we are.
        // This prevents a hard start if the position controller had the robot moving.
        integral1 = integral2 = integral3 = integral4 = 0;
        prevErr1  = prevErr2  = prevErr3  = prevErr4  = 0;
      }
      currentState = NAV2_DRIVE;

      current_Vx = rampToward(current_Vx, cmd_vx, ACCEL_STEP, DECEL_STEP);
      current_Vy = rampToward(current_Vy, cmd_vy, ACCEL_STEP, DECEL_STEP);
      current_Wz = rampToward(current_Wz, cmd_wz, ACCEL_STEP, DECEL_STEP);
      Vx = current_Vx; Vy = current_Vy; Wz = current_Wz;

      // Keep position targets locked to current odom so when cmd_vel stops,
      // the position controller has a sane target to hold — no lurch forward
      target_x     = odom_x;
      target_y     = odom_y;
      target_theta = odom_theta;
    }
  }

  // ── cmd_vel timed out (no packet in 150ms) ──────────────────────────────
  else {
    // Ramp to zero — same motor protection, same reason as above
    current_Vx = rampToward(current_Vx, 0, ACCEL_STEP, DECEL_STEP);
    current_Vy = rampToward(current_Vy, 0, ACCEL_STEP, DECEL_STEP);
    current_Wz = rampToward(current_Wz, 0, ACCEL_STEP, DECEL_STEP);
    Vx = current_Vx; Vy = current_Vy; Wz = current_Wz;

    if (abs(current_Vx) < 1.0f && abs(current_Vy) < 1.0f && abs(current_Wz) < 1.0f) {
      if (currentState == NAV2_DRIVE) {
        target_x     = odom_x;
        target_y     = odom_y;
        target_theta = odom_theta;
        integral1 = integral2 = integral3 = integral4 = 0;
        prevErr1  = prevErr2  = prevErr3  = prevErr4  = 0;
      }
      positionController();
    }
  }

  mecanumControl();
  pidCalculation();
  outputMotors();

  updateAsmeServo();
  updateArmSequenceStateMachine();
  updateChassisMacros();
  updateSpearServos();
  moveSpearServo();
  frontLift.update();
  backLift.update();
  updateDownSequence();
  updateLEDs();
  updateBuzzer();
}
