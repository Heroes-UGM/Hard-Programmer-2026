#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <Encoder.h>

// ==============================================================================
// Hardware Configuration
// ==============================================================================
// PCA9685 I2C Address (Default is 0x40)
Adafruit_PWMServoDriver pca40 = Adafruit_PWMServoDriver(0x40);

const int LIFT_MAX_PWM = 2000; 

// Motor Pins
#define M8A 5  // Front Lift A
#define M8B 8  // Front Lift B
#define M9A 6  // Back Lift A
#define M9B 7  // Back Lift B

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
  2350, // Lift max pwm 
  1600, // retract Max pwm
  600,  // Increased Hold PWM to counter weight/slip
  2300, // Specific Front target count
  0     // Front retract target
};

LiftMechanism backLift  = {
  "BACK",  M9A, M9B, BACK_PNEUMATIC_PIN,  &encBack,  
  2000, // Lift max pwm
  1800, //retract max pwm
  300,  // Hold PWM
  2350, // Specific Back target count
  0     // Back retract target
};


// ==============================================================================
// Main Setup & Loop
// ==============================================================================
void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000); 

  Serial.println("System Initializing...");

  pca40.begin();
  pca40.setOscillatorFrequency(27000000);
  pca40.setPWMFreq(1600); 

  frontLift.init();
  backLift.init();

  Serial.println("Ready. Commands:");
  Serial.println("M X Y, P X Y, PWM X Y, POS X Y");
  Serial.println("SEQ LIFT, SEQ RETRACT, SEQ TIME LIFT, SEQ TIME RETRACT");
}

void loop() {
  if (Serial.available() > 0) {
    String input = Serial.readStringUntil('\n');
    input.trim();
    input.toUpperCase();

    if (input.startsWith("M")) {
      int frontCmd = input.substring(2, 3).toInt();
      int backCmd = input.substring(4, 5).toInt();
      
      if (frontCmd == 1) frontLift.startManual(2400);
      else if (frontCmd == 0) frontLift.stopManual();
      
      if (backCmd == 1) backLift.startManual(LIFT_MAX_PWM);
      else if (backCmd == 0) backLift.stopManual();
    } 
    
    else if (input.startsWith("PWM ")) {
      int frontPWM = 0, backPWM = 0;
      if (sscanf(input.c_str(), "PWM %d %d", &frontPWM, &backPWM) == 2) {
        frontLift.state = STATE_IDLE; 
        backLift.state = STATE_IDLE;
        
        frontLift.setMotorSpeed(frontPWM);
        backLift.setMotorSpeed(backPWM);
        
        Serial.print("Test Raw PWM -> Depan: "); 
        Serial.print(frontPWM);
        Serial.print(" | Belakang: "); 
        Serial.println(backPWM);
      }
    }
    
    else if (input.startsWith("POS ")) {
      long frontTarget = 0, backTarget = 0;
      if (sscanf(input.c_str(), "POS %ld %ld", &frontTarget, &backTarget) == 2) {
        frontLift.setTargetPosition(frontTarget);
        backLift.setTargetPosition(backTarget);
      } else {
        Serial.println("[ERROR] Format salah! Gunakan: POS <front_ticks> <back_ticks>");
      }
    }

    else if (input.startsWith("P")) {
      int frontCmd = input.substring(2, 3).toInt();
      int backCmd = input.substring(4, 5).toInt();
      
      frontLift.setPneumatic(frontCmd == 1);
      backLift.setPneumatic(backCmd == 1);
      Serial.println("Pneumatics updated.");
    }
    
    else if (input == "FRONT SEQ LIFT") frontLift.triggerLiftSequence();
    else if (input == "BACK SEQ LIFT") backLift.triggerLiftSequence();
    else if (input == "FRONT SEQ RETRACT") frontLift.triggerRetractSequence();
    else if (input == "BACK SEQ RETRACT") backLift.triggerRetractSequence();
    
    else if (input == "FRONT SEQ TIME LIFT") frontLift.triggerTimeLiftSequence();
    else if (input == "BACK SEQ TIME LIFT") backLift.triggerTimeLiftSequence();
    else if (input == "FRONT SEQ TIME RETRACT") frontLift.triggerTimeRetractSequence();
    else if (input == "BACK SEQ TIME RETRACT") backLift.triggerTimeRetractSequence();

    else if (input == "SEQ LIFT") {
      frontLift.triggerLiftSequence();
      backLift.triggerLiftSequence();
    }
    else if (input == "SEQ RETRACT") {
      frontLift.triggerRetractSequence();
      backLift.triggerRetractSequence();
    }

    else if (input == "SEQ TIME LIFT") {
      frontLift.triggerTimeLiftSequence();
      backLift.triggerTimeLiftSequence();
    }
    else if (input == "SEQ TIME RETRACT") {
      frontLift.triggerTimeRetractSequence();
      backLift.triggerTimeRetractSequence();
    }
  }

  frontLift.update();
  backLift.update();
}
