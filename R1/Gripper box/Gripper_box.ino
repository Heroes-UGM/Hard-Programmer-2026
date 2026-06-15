#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// =========================================================
// FILE 2 — ARM CONTROLLER (Pico 2W)
// UPDATED: M7 Time-Based Control for Box Heights 20, 40, 60
// =========================================================

// --- PCA9685 ON Wire1 (I2C1) ---
Adafruit_PWMServoDriver pca41 = Adafruit_PWMServoDriver(0x41, Wire1);

// --- SERVO CONFIGURATION & INITIAL STATES ---
// --- SERVO CONFIGURATION & INITIAL STATES ---
#define SERVO_CHANNEL    0     
int servoCurrentPulse    = 3500; 
int servoTargetPulse     = 3500; 
const int SERVO_STEP_MS  = 5;    

// Calibrate these boundaries to find your servo's true mechanical limits
const int PULSE_MIN      = 500;  // Lower this slightly if it won't reach 0°
const int PULSE_MAX      = 3500; // Raise this slightly if it won't reach 180°

// --- PIN DEFINITIONS ---
#define M7_CW    17
#define M7_CCW   16
#define M8_CW    18
#define M8_CCW   6
#define M9_CW    19
#define M9_CCW   7

// --- GLOBAL VARIABLES FOR TIME-BASED M7 CONTROL ---
unsigned long m7_cw_duration  = 5931; // Default Tinggi 20
unsigned long m7_ccw_duration = 4012; // Default Tinggi 20
int           activeBoxHeight = 20;

// --- MANUAL TIMER TRACKING ---
unsigned long m7ManualStart = 0;
unsigned long m8ManualStart = 0;
unsigned long m9ManualStart = 0;
bool m7ManualRunning = false;
bool m8ManualRunning = false;
bool m9ManualRunning = false;

// --- STATE MACHINE ENUMS ---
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

ArmState      activeArmState  = ARM_IDLE;
unsigned long armStateTimer   = 0;

bool          isArmDelayPhase = false;
unsigned long armDelayTimer   = 0;
const unsigned long ARM_POST_MOVE_DELAY = 500;

// Function Prototypes
void updateArmSequenceStateMachine();
void armMotorCW(uint8_t pinCW, uint8_t pinCCW, int speed = 2048);
void armMotorCCW(uint8_t pinCW, uint8_t pinCCW, int speed = 2048);
void armMotorStop(uint8_t pinCW, uint8_t pinCCW);
void printCommandMenu();
void motorPinSetup(uint8_t pin);
void moveServoSmooth(uint8_t channel, int &currentPulse, int targetPulse, unsigned long stepDelayMs);
void setServoDegree(int degrees);

void motorPinSetup(uint8_t pin) {
  pinMode(pin, OUTPUT);
  analogWrite(pin, 0);
}

void setup() {
  Serial.begin(115200);

  unsigned long serialTimeout = millis();
  while (!Serial && (millis() - serialTimeout < 3000)) {
    delay(10);
  }
  
  analogWriteResolution(12); 

  Serial.println("\n=================================");
  Serial.println("[BOOT] Pico 2W Alive & Executing Setup...");

  // --- Pico 2W Wire1 pin assignment ---
  Wire1.setSDA(2);   // GP2
  Wire1.setSCL(3);   // GP3
  Wire1.begin();
  Serial.println("[BOOT] Wire1 Bus (GP2/GP3) Initialized.");

  // Initialize PCA9685
  pca41.begin();
  pca41.setOscillatorFrequency(25000000);
  pca41.setPWMFreq(50); // Standard Servo Frequency (50Hz)
  
  // Set initial home position instantly
  uint32_t initialTicks = (uint32_t)((servoCurrentPulse * 4096.0) / 20000.0);
  pca41.setPWM(SERVO_CHANNEL, 0, initialTicks);
  Serial.println("[BOOT] PCA9685 Servo Channel Configured to 50Hz.");
  
  // Initialize native microcontroller hardware PWM pins safely
  motorPinSetup(M7_CW);  motorPinSetup(M7_CCW);
  motorPinSetup(M8_CW);  motorPinSetup(M8_CCW);
  motorPinSetup(M9_CW);  motorPinSetup(M9_CCW);

  armMotorStop(M7_CW, M7_CCW);
  armMotorStop(M8_CW, M8_CCW);
  armMotorStop(M9_CW, M9_CCW);
  Serial.println("[BOOT] Safe State Applied: All Repinned Motors Stopped.");

  delay(500);
  printCommandMenu();
}

void loop() {
  // Constantly process non-blocking smooth servo updates
  moveServoSmooth(SERVO_CHANNEL, servoCurrentPulse, servoTargetPulse, SERVO_STEP_MS);

  // Constantly process non-blocking DC Motor state machine sequences
  updateArmSequenceStateMachine();

  if (Serial.available() > 0) {
    // Peek at the first character in the buffer without pulling it out
    char peekChar = Serial.peek();

    // // If it's a digit, we parse it entirely as an angle integer (e.g. 100)
    // if (isDigit(peekChar)) {
    //   int incomingDegree = Serial.parseInt();
      
    //   // Clean up trailing line endings from terminal configuration
    //   while (Serial.available() > 0 && (Serial.peek() == '\n' || Serial.peek() == '\r')) {
    //     Serial.read();
    //   }
      
    //   setServoDegree(incomingDegree);
    // } 
    // // Otherwise, process standard individual character command flags
    // else {
      char command = Serial.read();
      if (command == '\n' || command == '\r' || command == ' ') return;

      unsigned long now = millis();

      switch (command) {
        // --- TRIGGER SEQUENCES BY HEIGHT PROFILE ---
        case 'j': // Tinggi 20
          if (activeArmState == ARM_IDLE) { 
            activeBoxHeight = 20; m7_cw_duration = 3988; m7_ccw_duration = 4012;
            activeArmState = STATE_S1_START; isArmDelayPhase = false; 
          } 
          break;
        case 'u': // Tinggi 40
          if (activeArmState == ARM_IDLE) { 
            activeBoxHeight = 40; m7_cw_duration = 3909; m7_ccw_duration = 2028;
            activeArmState = STATE_S1_START; isArmDelayPhase = false; 
          } 
          break;
        case 'i': // Tinggi 60
          if (activeArmState == ARM_IDLE) { 
            activeBoxHeight = 60; m7_cw_duration = 2652; m7_ccw_duration = 1529;
            activeArmState = STATE_S1_START; isArmDelayPhase = false; 
          } 
          break;

        case 'k': 
          if (activeArmState == ARM_IDLE) { activeArmState = STATE_S0_START; isArmDelayPhase = false; } 
          break;

        // Manual M7 Control
        case '1':
          armMotorCW(M7_CW, M7_CCW);
          if (!m7ManualRunning) { m7ManualStart = now; m7ManualRunning = true; Serial.println("M7 CW Start"); }
          break;
        case '2':
          armMotorCCW(M7_CW, M7_CCW);
          if (!m7ManualRunning) { m7ManualStart = now; m7ManualRunning = true; Serial.println("M7 CCW Start"); }
          break;
        case '0':
        case '9':
          armMotorStop(M7_CW, M7_CCW);
          if (m7ManualRunning) {
            Serial.print("M7 Stop. Duration: "); Serial.print(now - m7ManualStart); Serial.println(" ms");
            m7ManualRunning = false;
          }
          break;

        // Manual M8 Control
        case '4':
          armMotorCW(M8_CW, M8_CCW,3482);
          if (!m8ManualRunning) { m8ManualStart = now; m8ManualRunning = true; Serial.println("M8 CW Start"); }
          break;
        case '5':
          armMotorCCW(M8_CW, M8_CCW, 3482);
          if (!m8ManualRunning) { m8ManualStart = now; m8ManualRunning = true; Serial.println("M8 CCW Start"); }
          break;
        case '3':
          armMotorStop(M8_CW, M8_CCW);
          if (m8ManualRunning) {
            Serial.print("M8 Stop. Duration: "); Serial.print(now - m8ManualStart); Serial.println(" ms");
            m8ManualRunning = false;
          }
          break;

        // Manual M9 Control
        case '7':
          armMotorCW(M9_CW, M9_CCW, 3482);
          if (!m9ManualRunning) { m9ManualStart = now; m9ManualRunning = true; Serial.println("M9 CW Start"); }
          break;
        case '8':
          armMotorCCW(M9_CW, M9_CCW, 3482);
          if (!m9ManualRunning) { m9ManualStart = now; m9ManualRunning = true; Serial.println("M9 CCW Start"); }
          break;
        case '6':
          armMotorStop(M9_CW, M9_CCW);
          if (m9ManualRunning) {
            Serial.print("M9 Stop. Duration: "); Serial.print(now - m9ManualStart); Serial.println(" ms");
            m9ManualRunning = false;
          }
          break;

        case '?': printCommandMenu(); break;
      }
    }
  }
// }

// --- NON-BLOCKING SEQUENCE STATE MACHINE ---
void updateArmSequenceStateMachine() {
  if (activeArmState == ARM_IDLE) return;
  unsigned long now = millis();

  switch (activeArmState) {

    // =========================================
    // SEQUENCE 1 — PICK
    // =========================================
    case STATE_S1_START:
      Serial.print("[Seq 1 PICK] Profile Box Tinggi: "); Serial.println(activeBoxHeight);
      Serial.print("[Seq 1 PICK] 1/4: M7 CW maju ke PICK selama "); Serial.print(m7_cw_duration); Serial.println("ms");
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
          Serial.println("[Seq 1 PICK] 2/4: M8 Tutup gripper (CW 650ms)");
          armMotorCW(M8_CW, M8_CCW,3482);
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
          Serial.println("[Seq 1 PICK] 3/4: M9 Naik (CCW 210ms)");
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
          Serial.print("[Seq 1 PICK] 4/4: M7 CCW mundur ke HOME selama "); Serial.print(m7_ccw_duration); Serial.println("ms");
          armMotorCCW(M7_CW, M7_CCW);
          armStateTimer  = now;
          activeArmState  = STATE_S1_M7_BELAKANG;
        }
      }
      break;

    case STATE_S1_M7_BELAKANG:
      if (now - armStateTimer >= m7_ccw_duration) {
        armMotorStop(M7_CW, M7_CCW);
        Serial.println("[Seq 1 PICK] COMPLETE.");
        activeArmState = ARM_IDLE;
      }
      break;

    // =========================================
    // SEQUENCE 0 — DROP
    // =========================================
    case STATE_S0_START:
      Serial.println("[Seq 0 DROP] 1/2: Memulai gerak M7 DROP...");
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
          Serial.println("[Seq 0 DROP] 2/2: Buka M8 Gripper (CCW 411ms)");
          armMotorCCW(M8_CW, M8_CCW, 3482);
          armStateTimer = now;
        }
      } else {
        if (now - armStateTimer >= 411) {
          armMotorStop(M8_CW, M8_CCW);
          Serial.println("[Seq 0 DROP] COMPLETE.");
          activeArmState = ARM_IDLE;
        }
      }
      break;

    default: activeArmState = ARM_IDLE; break;
  }
}

// --- DIRECT PIN HARDWARE MOTOR MOTOR DRIVE HELPERS ---
void armMotorCW(uint8_t pinCW, uint8_t pinCCW, int speed) {
  analogWrite(pinCW,  speed);
  analogWrite(pinCCW, 0);
}
void armMotorCCW(uint8_t pinCW, uint8_t pinCCW, int speed) {
  analogWrite(pinCW,  0);
  analogWrite(pinCCW, speed);
}
void armMotorStop(uint8_t pinCW, uint8_t pinCCW) {
  analogWrite(pinCW,  0);
  analogWrite(pinCCW, 0);
}

/**
 * Maps 0 - 180 degrees into the calibrated physical pulse window.
 */
void setServoDegree(int degrees) {
  degrees = constrain(degrees, 0, 180);
  // Map using our adjusted boundary variables
  servoTargetPulse = map(degrees, 0, 180, PULSE_MIN, PULSE_MAX);
  
  Serial.print("[SERVO] Targeting Angle: ");
  Serial.print(degrees);
  Serial.print("° (Target Pulse: ");
  Serial.print(servoTargetPulse);
  Serial.println(" us)");
}

/**
 * Non-blocking driver routine that smoothly shifts a single servo's width
 * step-by-step toward a chosen pulse target at regular delay steps.
 */
void moveServoSmooth(uint8_t channel, int &currentPulse, int targetPulse, unsigned long stepDelayMs) {
  static unsigned long lastServoStepTime = 0;
  unsigned long now = millis();

  targetPulse = constrain(targetPulse, PULSE_MIN, PULSE_MAX);

  if (now - lastServoStepTime >= stepDelayMs && currentPulse != targetPulse) {
    lastServoStepTime = now;

    if (currentPulse < targetPulse) {
      currentPulse++;
    } else {
      currentPulse--;
    }

    // Fixed data type to standard uint16_t to stop bit truncation
    uint16_t pcaTicks = (uint16_t)((currentPulse * 4096.0) / 20000.0);
    pca41.setPWM(channel, 0, pcaTicks);
  }
}

// --- SERIAL INTERFACE MENU ---
void printCommandMenu() {
  Serial.println("\n--- PICO 2W HW-MAPPED CONTROLLER MENU ---");
  Serial.println("[Type an angle 0-180] Move Servo smoothly (e.g. type '100' and press send)");
  Serial.println("[j] Run Sequence 1: PICK Box Tinggi 20");
  Serial.println("[u] Run Sequence 1: PICK Box Tinggi 40");
  Serial.println("[i] Run Sequence 1: PICK Box Tinggi 60");
  Serial.println("[k] Run Sequence 0: DROP");
  Serial.println("-----------------------------------");
  Serial.println("[1] M7 CW   | [2] M7 CCW  | [0/9] M7 STOP");
  Serial.println("[4] M8 CW   | [5] M8 CCW  | [3] M8 STOP");
  Serial.println("[7] M9 CW   | [8] M9 CCW  | [6] M9 STOP");
  Serial.println("[?] Show menu");
  Serial.println("-----------------------------------\n");
}
