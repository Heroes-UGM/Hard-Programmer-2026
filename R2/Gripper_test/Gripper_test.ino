#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);
Adafruit_PWMServoDriver pwm1 = Adafruit_PWMServoDriver(0x60);
// Pin Definitions for DC Motors (M5 & M6)
#define M5A 15//11  15
#define M5B 10//10  10
#define M6A 8//12   12 
#define M6B 5//9

#define ASME_SERVO_PIN 3

// --- KALIBRASI ASME-04 ---
#define SERVOMIN  102 
#define SERVOMAX  512 
#define SERVO_PHYSICAL_MAX 300 
#define SOFTWARE_LIMIT_MAX 300 

// --- MANUAL CONTROL TIMER VARIABLES ---a
unsigned long m5ManualStart = 0;
unsigned long m6ManualStart = 0;
bool m5ManualRunning = false;
bool m6ManualRunning = false;

// --- NON-BLOCKING ASME STATE VARIABLES ---
int currentAsmeAngle = 0;
int targetAsmeAngle = 0;
int currentPulse = 102; 
int targetPulse = 102;
int stepDir = 1;
unsigned long lastServoStepTime = 0; 

bool isServoMoving = false;          
bool isServoWaiting = false;         
unsigned long servoWaitTimer = 0;    
const unsigned long SERVO_POST_MOVE_DELAY = 300; 

int customStepDelay = 0; 

// --- NON-BLOCKING SEQUENCE STATE MACHINE ---
enum SequenceState {
  STATE_IDLE,
  
  // Sequence 1: Grab Put Up (M6 Restored + 45 Degree target)
  STATE_S1_START,
  STATE_S1_M5_CCW_PRE,
  STATE_S1_WAIT_SERVO_90,
  STATE_S1_M6_CW,
  STATE_S1_M5_CW_FINAL,
  STATE_S1_WAIT_SERVO_300,

  // Sequence 2: Arm Down Without Box
  STATE_S2_START,
  STATE_S2_M6_CW, 
  STATE_S2_WAIT_SERVO_90,
  STATE_S2_WAIT_SERVO_0,

  // Sequence 3: Grab Box on Robot (260 Step)
  STATE_S3_START,
  STATE_S3_WAIT_SERVO_300,
  STATE_S3_M6_CW, 
  STATE_S3_WAIT_SERVO_260,
  STATE_S3_WAIT_SERVO_90,
  STATE_S3_WAIT_SERVO_0,

  // Sequence 4: Place Box
  STATE_S4_START,
  STATE_S4_WAIT_SERVO_90,
  STATE_S4_M5_CCW,
  STATE_S4_M6_CW, 
  STATE_S4_M5_CW,

  // Sequence 5: Grab Box Only
  STATE_S5_START,
  STATE_S5_M5_CCW_PRE,
  STATE_S5_WAIT_SERVO_90,
  STATE_S5_M6_CCW, 
  STATE_S5_M5_CW_FINAL
};

SequenceState activeState = STATE_IDLE;
unsigned long stateTimer = 0; 

// Function Prototypes
void moveAsmeServoNonBlocking(int targetAngle, int speedOverride = 0);
void updateAsmeServo();
void updateSequenceStateMachine();
void runMotorCW(uint8_t pinA, uint8_t pinB);
void runMotorCCW(uint8_t pinA, uint8_t pinB);
void stopMotor(uint8_t pinA, uint8_t pinB);
void setServoAngleRaw(uint8_t pin, int angle);
void printCommandMenu();

void setup() {
  Serial.begin(115200);
  pwm.begin();
  pwm.setOscillatorFrequency(27000000); 
  pwm.setPWMFreq(50);  
  pwm1.begin();
  pwm1.setOscillatorFrequency(27000000); 
  pwm1.setPWMFreq(50);  

  stopMotor(M5A, M5B);
  stopMotor(M6A, M6B);
  
  setServoAngleRaw(ASME_SERVO_PIN, currentAsmeAngle);
  
  delay(500);
  printCommandMenu();
}

void loop() {
  updateAsmeServo();
  updateSequenceStateMachine();

  if (Serial.available() > 0) {
    char command = Serial.read();
    if (command == '\n' || command == '\r' || command == ' ') return; 

    unsigned long now = millis();

    switch(command) {
      // Automatic Sequences
      case 'j': if (activeState == STATE_IDLE) activeState = STATE_S1_START; break;
      case 'k': if (activeState == STATE_IDLE) activeState = STATE_S2_START; break;
      case 'l': if (activeState == STATE_IDLE) activeState = STATE_S3_START; break;
      case 'm': if (activeState == STATE_IDLE) activeState = STATE_S4_START; break;
      case 'n': if (activeState == STATE_IDLE) activeState = STATE_S5_START; break;

      // Manual M5 (Gripper/Base)
      case '1': 
        runMotorCW(M5A, M5B);  
        if (!m5ManualRunning) { m5ManualStart = now; m5ManualRunning = true; Serial.println("M5 CW Start"); }
        break; 
      case '2': 
        runMotorCCW(M5A, M5B); 
        if (!m5ManualRunning) { m5ManualStart = now; m5ManualRunning = true; Serial.println("M5 CCW Start"); }
        break; 
      case '0': 
        stopMotor(M5A, M5B);   
        if (m5ManualRunning) {
          Serial.print("M5 Stop. Duration: "); Serial.print(now - m5ManualStart); Serial.println(" ms");
          m5ManualRunning = false;
        }
        break;

      // Manual M6 (Arm Motor)
      case '4': 
        runMotorCW(M6A, M6B);  
        if (!m6ManualRunning) { m6ManualStart = now; m6ManualRunning = true; Serial.println("M6 CW Start"); }
        break; 
      case '5': 
        runMotorCCW(M6A, M6B); 
        if (!m6ManualRunning) { m6ManualStart = now; m6ManualRunning = true; Serial.println("M6 CCW Start"); }
        break; 
      case '3': 
        stopMotor(M6A, M6B);   
        if (m6ManualRunning) {
          Serial.print("M6 Stop. Duration: "); Serial.print(now - m6ManualStart); Serial.println(" ms");
          m6ManualRunning = false;
        }
        break;
      
      // Servo Control
      case 'a': moveAsmeServoNonBlocking(Serial.parseInt()); break;
      case 'h': 
        currentAsmeAngle = constrain(Serial.parseInt(), 0, SOFTWARE_LIMIT_MAX);
        Serial.print("Angle Synced to: "); Serial.println(currentAsmeAngle);
        break;
      case 'x': 
  // Pindah instan ke sudut atas (misal pulsa 450)
  pwm1.setPWM(ASME_SERVO_PIN, 0, 450); 
  Serial.println("Direct Jump Test");
  break;
      // Help
      case '?': printCommandMenu(); break;
    }
  }
}

// --- NON-BLOCKING SEQUENCE STATE MACHINE ---
void updateSequenceStateMachine() {
  if (activeState == STATE_IDLE) return;
  unsigned long now = millis();

  switch (activeState) {
    // ==========================================
    // SEQUENCE 1: GRAB PUT UP (Restored M6)
    // ==========================================
    case STATE_S1_START:
      Serial.println("[S1] Starting: M5 CCW pulse");
      stateTimer = now;
      runMotorCCW(M5A, M5B);
      activeState = STATE_S1_M5_CCW_PRE;
      break;

    case STATE_S1_M5_CCW_PRE:
      if (now - stateTimer >= 300) {
        stopMotor(M5A, M5B);
        moveAsmeServoNonBlocking(90); // Target changed to 45
        activeState = STATE_S1_WAIT_SERVO_90;
      }
      break;

    case STATE_S1_WAIT_SERVO_90:
      if (!isServoMoving) {
        stateTimer = now;
        runMotorCW(M6A, M6B); // Restored M6 Movement
        activeState = STATE_S1_M6_CW;
      }
      break;

    case STATE_S1_M6_CW:
      if (now - stateTimer >= 525) {
        stopMotor(M6A, M6B);
        stateTimer = now;
        runMotorCW(M5A, M5B);
        activeState = STATE_S1_M5_CW_FINAL;
      }
      break;

    case STATE_S1_M5_CW_FINAL:
      if (now - stateTimer >= 300) {
        stopMotor(M5A, M5B);
        moveAsmeServoNonBlocking(300);
        activeState = STATE_S1_WAIT_SERVO_300;
      }
      break;

    case STATE_S1_WAIT_SERVO_300:
      if (!isServoMoving) { Serial.println("[S1] Complete"); activeState = STATE_IDLE; }
      break;

    // --- SEQUENCE 2: Arm Down WO Box ---
    case STATE_S2_START:
      stateTimer = now;
      runMotorCCW(M6A, M6B);
      activeState = STATE_S2_M6_CW;
      break;
    case STATE_S2_M6_CW:
      if (now - stateTimer >= 500) {
        stopMotor(M6A, M6B);
        moveAsmeServoNonBlocking(90);
        activeState = STATE_S2_WAIT_SERVO_90;
      }
      break;
    case STATE_S2_WAIT_SERVO_90:
      if (!isServoMoving) {
        moveAsmeServoNonBlocking(0);
        activeState = STATE_S2_WAIT_SERVO_0;
      }
      break;
    case STATE_S2_WAIT_SERVO_0:
      if (!isServoMoving) { Serial.println("[S2] Complete"); activeState = STATE_IDLE; }
      break;

    // --- SEQUENCE 3: Grab Box on Robot ---
    case STATE_S3_START:
      moveAsmeServoNonBlocking(300);
      activeState = STATE_S3_WAIT_SERVO_300;
      break;
    case STATE_S3_WAIT_SERVO_300:
      if (!isServoMoving) {
        stateTimer = now;
        runMotorCW(M6A, M6B);
        activeState = STATE_S3_M6_CW;
      }
      break;
    case STATE_S3_M6_CW:
      if (now - stateTimer >= 525) {
        stopMotor(M6A, M6B);
        moveAsmeServoNonBlocking(260, 10); // 10ms custom delay
        activeState = STATE_S3_WAIT_SERVO_260;
      }
      break;
    case STATE_S3_WAIT_SERVO_260:
      if (!isServoMoving) {
        moveAsmeServoNonBlocking(90);
        activeState = STATE_S3_WAIT_SERVO_90;
      }
      break;
    case STATE_S3_WAIT_SERVO_90:
      if (!isServoMoving) {
        moveAsmeServoNonBlocking(0);
        activeState = STATE_S3_WAIT_SERVO_0;
      }
      break;
    case STATE_S3_WAIT_SERVO_0:
      if (!isServoMoving) { Serial.println("[S3] Complete"); activeState = STATE_IDLE; }
      break;

    // --- SEQUENCE 4: Place Box ---
    case STATE_S4_START:
      moveAsmeServoNonBlocking(90);
      activeState = STATE_S4_WAIT_SERVO_90;
      break;
    case STATE_S4_WAIT_SERVO_90:
      if (!isServoMoving) {
        stateTimer = now;
        runMotorCCW(M5A, M5B);
        activeState = STATE_S4_M5_CCW;
      }
      break;
    case STATE_S4_M5_CCW:
      if (now - stateTimer >= 300) {
        stopMotor(M5A, M5B);
        stateTimer = now;
        runMotorCCW(M6A, M6B);
        activeState = STATE_S4_M6_CW;
      }
      break;
    case STATE_S4_M6_CW:
      if (now - stateTimer >= 500) {
        stopMotor(M6A, M6B);
        stateTimer = now;
        runMotorCW(M5A, M5B);
        activeState = STATE_S4_M5_CW;
      }
      break;
    case STATE_S4_M5_CW:
      if (now - stateTimer >= 250) {
        stopMotor(M5A, M5B);
        Serial.println("[S4] Complete");
        activeState = STATE_IDLE;
      }
      break;

    // --- SEQUENCE 5: Grab Box Only ---
    case STATE_S5_START:
      stateTimer = now;
      runMotorCCW(M5A, M5B);
      activeState = STATE_S5_M5_CCW_PRE;
      break;
    case STATE_S5_M5_CCW_PRE:
      if (now - stateTimer >= 300) {
        stopMotor(M5A, M5B);
        moveAsmeServoNonBlocking(90);
        activeState = STATE_S5_WAIT_SERVO_90;
      }
      break;
    case STATE_S5_WAIT_SERVO_90:
      if (!isServoMoving) {
        stateTimer = now;
        runMotorCW(M6A, M6B);
        activeState = STATE_S5_M6_CCW;
      }
      break;
    case STATE_S5_M6_CCW:
      if (now - stateTimer >= 525) {
        stopMotor(M6A, M6B);
        stateTimer = now;
        runMotorCW(M5A, M5B);
        activeState = STATE_S5_M5_CW_FINAL;
      }
      break;
    case STATE_S5_M5_CW_FINAL:
      if (now - stateTimer >= 300) {
        stopMotor(M5A, M5B);
        Serial.println("[S5] Complete");
        activeState = STATE_IDLE;
      }
      break;
      
    default: activeState = STATE_IDLE; break;
  }
}

// --- CORE NON-BLOCKING SERVO ENGINE ---
void moveAsmeServoNonBlocking(int targetAngle, int speedOverride) {
  targetAngle = constrain(targetAngle, 0, SOFTWARE_LIMIT_MAX);
  if (targetAngle == currentAsmeAngle) return;
  targetAsmeAngle = targetAngle;
  customStepDelay = speedOverride;
  currentPulse = map(currentAsmeAngle, 0, SERVO_PHYSICAL_MAX, SERVOMIN, SERVOMAX);
  targetPulse  = map(targetAsmeAngle, 0, SERVO_PHYSICAL_MAX, SERVOMIN, SERVOMAX);
  stepDir = (targetPulse > currentPulse) ? 1 : -1;
  isServoMoving = true;
  isServoWaiting = false; 
}

void updateAsmeServo() {
  unsigned long currentTime = millis();
  if (isServoWaiting) {
    if (currentTime - servoWaitTimer >= SERVO_POST_MOVE_DELAY) {
      isServoWaiting = false;
      isServoMoving = false; 
    }
    return;
  }
  if (!isServoMoving) return; 
  int tempAngle = map(currentPulse, SERVOMIN, SERVOMAX, 0, SERVO_PHYSICAL_MAX);
  int stepDelay = (customStepDelay > 0) ? customStepDelay : ((stepDir == -1) ? 25 : ((tempAngle < 120) ? 20 : 25));

  if (currentTime - lastServoStepTime >= (unsigned long)stepDelay) {
    lastServoStepTime = currentTime;
    
    // --- FORCE MAXIMUM TORQUE ---
    // When going down (stepDir == -1), use tiny steps (1) so gravity doesn't slam it.
    // When going UP (stepDir == 1) against a load, jump by 5 or 6 units to force maximum power.
    int stepSize = (stepDir == 1) ? 2 : 1; 
    
    int currentJump = min((int)abs(currentPulse - targetPulse), stepSize);
    currentPulse += (stepDir * currentJump);
    pwm1.setPWM(ASME_SERVO_PIN, 0, currentPulse);
    currentAsmeAngle = map(currentPulse, SERVOMIN, SERVOMAX, 0, SERVO_PHYSICAL_MAX);
    if (currentPulse == targetPulse) {
      currentAsmeAngle = targetAsmeAngle;
      isServoWaiting = true;
      servoWaitTimer = currentTime; 
    }
  }
}

// --- UTILITIES & LEGEND ---
void printCommandMenu() {
  Serial.println("\n--- ROBOT COMMAND MENU ---");
  Serial.println("[j] Seq 1: Grab Put Up (M5 CCW -> S45 -> M6 CW -> M5 CW -> S300)");
  Serial.println("[k] Seq 2: Arm Down Without Box");
  Serial.println("[l] Seq 3: Grab Box on Robot (S300 -> M6 CW -> S260 Slow -> S90 -> S0)");
  Serial.println("[m] Seq 4: Place Box");
  Serial.println("[n] Seq 5: Grab Box Only");
  Serial.println("--------------------------");
  Serial.println("[1] M5 CW  | [2] M5 CCW | [0] M5 STOP (Shows Time)");
  Serial.println("[4] M6 CW  | [5] M6 CCW | [3] M6 STOP (Shows Time)");
  Serial.println("[a] + Angle: Move Servo to Angle (e.g. a180)");
  Serial.println("[h] + Angle: Force Sync Logic Angle (e.g. h0)");
  Serial.println("[?] Show this menu again");
  Serial.println("--------------------------\n");
}

void setServoAngleRaw(uint8_t pin, int angle) {
  uint16_t pulselen = map(angle, 0, SERVO_PHYSICAL_MAX, SERVOMIN, SERVOMAX);
  pwm1.setPWM(pin, 0, pulselen);
}

void runMotorCW(uint8_t pinA, uint8_t pinB) {
  pwm.setPWM(pinA, 0, 3482); pwm.setPWM(pinB, 0, 0); 
}
void runMotorCCW(uint8_t pinA, uint8_t pinB) {
  pwm.setPWM(pinA, 0, 0); pwm.setPWM(pinB, 0, 3482); 
}
void stopMotor(uint8_t pinA, uint8_t pinB) {
  pwm.setPWM(pinA, 0, 0); pwm.setPWM(pinB, 0, 0); 
}
