#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <Encoder.h>

// ==============================================================================
// Hardware Configuration
// ==============================================================================
// PCA9685 I2C Address (Default is 0x40, which matches your "channel 40" reference)
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

const int MAX_PWM = 2000; // User defined limit

// Encoders (Teensy Pins)
Encoder encFront(11, 10);
Encoder encBack(8, 9);

// Teensy Pins for Pneumatics
const int FRONT_PNEUMATIC_PIN = 23;
const int BACK_PNEUMATIC_PIN = 22;

// Sequence Mode Limits & Timings
const long LIFT_TARGET_COUNT = 1000;    // Target encoder count for lifting
const long RETRACT_TARGET_COUNT = 1000;  // Target encoder count for retracting
const unsigned long PNEUMATIC_DELAY = 100; // ms to wait for pneumatic to safely extend/retract
const unsigned long TIME_SEQUENCE_DURATION = 1300; // ms to run motors in time-based sequence

// ==============================================================================
// System State Management
// ==============================================================================
enum SystemState {
  STATE_IDLE,
  STATE_MANUAL,
  
  // Encoder Sequence States
  STATE_SEQ_LIFT_MOVING,
  STATE_SEQ_LIFT_HOLDING,
  STATE_SEQ_RETRACT_WAIT_PNEUMATIC,
  STATE_SEQ_RETRACT_MOVING,
  STATE_SEQ_RETRACT_HOLDING,
  
  // Time-Based Sequence States
  STATE_SEQ_TIME_LIFT_MOVING,
  STATE_SEQ_TIME_LIFT_HOLDING,           // NEW: Dedicated holding state for time sequence
  STATE_SEQ_TIME_RETRACT_WAIT_PNEUMATIC,
  STATE_SEQ_TIME_RETRACT_MOVING,
  STATE_SEQ_TIME_RETRACT_HOLDING         // NEW: Dedicated holding state for time sequence
};

// Updated Position Controller Tuning
const float Kp = 3.0;   // Proportional (Push to target)
const float Ki = 0.5;   // Integral (Push through steady resistance)
const float Kd = 0.1;   // Derivative (Dampen the momentum)
const int GRAVITY_BASE_PWM = 400; // Static baseline power just to hold load still

struct LiftMechanism {
  String name;
  uint8_t pwmPinA;
  uint8_t pwmPinB;
  uint8_t pneumaticPin;
  Encoder* encoder;
  
  SystemState state = STATE_IDLE;
  unsigned long timerStart = 0;
  unsigned long sequenceTimer = 0;
  long targetPosition = 0;

  // PID Variables
  float integralError = 0;
  long lastError = 0;
  unsigned long lastTime = 0;

  void init() {
    pinMode(pneumaticPin, OUTPUT);
    digitalWrite(pneumaticPin, LOW);
  }

  void setMotorSpeed(int speed) {
    speed = constrain(speed, -MAX_PWM, MAX_PWM);
    if (speed > 0) {
      pwm.setPWM(pwmPinA, 0, speed);
      pwm.setPWM(pwmPinB, 0, 0);
    } else if (speed < 0) {
      pwm.setPWM(pwmPinA, 0, 0);
      pwm.setPWM(pwmPinB, 0, abs(speed));
    } else {
      pwm.setPWM(pwmPinA, 0, 0);
      pwm.setPWM(pwmPinB, 0, 0);
    }
  }

  void setPneumatic(bool active) {
    digitalWrite(pneumaticPin, active ? HIGH : LOW);
  }

  // --- PID CONTROLLER (Used only by Encoder Sequence) ---
  void holdPositionController() {
    unsigned long currentTime = millis();
    float dt = (currentTime - lastTime) / 1000.0; // Convert to seconds
    
    if (dt <= 0.0) return; 

    long currentPos = encoder->read();
    long error = targetPosition - currentPos;
    
    integralError += (error * dt);
    integralError = constrain(integralError, -2000, 2000); 

    float derivative = (error - lastError) / dt;
    
    float controlSignal = (error * Kp) + (integralError * Ki) + (derivative * Kd);
    
    if (targetPosition > 0) { 
        controlSignal += GRAVITY_BASE_PWM; 
    }

    setMotorSpeed((int)controlSignal);
    
    lastError = error;
    lastTime = currentTime;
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
    targetPosition = LIFT_TARGET_COUNT;
    state = STATE_SEQ_LIFT_MOVING;
    setPneumatic(false);
    Serial.print(name); Serial.println(" Starting Encoder Lift Sequence...");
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
    Serial.print(name); Serial.println(" Starting Time-Based Lift Sequence (1500ms)...");
  }

  void triggerTimeRetractSequence() {
    setPneumatic(false);
    sequenceTimer = millis();
    state = STATE_SEQ_TIME_RETRACT_WAIT_PNEUMATIC;
    Serial.print(name); Serial.println(" Starting Time-Based Retract Sequence. Waiting for pneumatic...");
  }

  // State Machine update (Call in loop)
  void update() {
    switch (state) {
      case STATE_IDLE:
      case STATE_MANUAL:
        break;

      // ================= LIFTING (ENCODER) =================
      case STATE_SEQ_LIFT_MOVING:
        setMotorSpeed(MAX_PWM); 
        if (abs(encoder->read()) >= LIFT_TARGET_COUNT) {
          targetPosition = encoder->read(); 
          setPneumatic(true); 
          sequenceTimer = millis();
          state = STATE_SEQ_LIFT_HOLDING;
          Serial.print(name); Serial.println(" Lift target reached. Holding position & locking pneumatic.");
        }
        break;

      case STATE_SEQ_LIFT_HOLDING:
        holdPositionController(); // PID ACTIVE
        if (millis() - sequenceTimer >= PNEUMATIC_DELAY) {
          setMotorSpeed(0); 
          state = STATE_IDLE;
          Serial.print(name); Serial.println(" Pneumatic locked safely. Motor deactivated.");
        }
        break;

      // ================= RETRACTING (ENCODER) =================
      case STATE_SEQ_RETRACT_WAIT_PNEUMATIC:
        if (millis() - sequenceTimer >= PNEUMATIC_DELAY) {
          targetPosition = RETRACT_TARGET_COUNT; 
          state = STATE_SEQ_RETRACT_MOVING;
          Serial.print(name); Serial.println(" Pneumatic retracted. Lowering to encoder target...");
        }
        break;

      case STATE_SEQ_RETRACT_MOVING:
        setMotorSpeed(-MAX_PWM); 
        if (abs(encoder->read()) <= RETRACT_TARGET_COUNT) {
          targetPosition = encoder->read();
          sequenceTimer = millis();
          state = STATE_SEQ_RETRACT_HOLDING;
          Serial.print(name); Serial.println(" Retract target reached. Holding briefly.");
        }
        break;

      case STATE_SEQ_RETRACT_HOLDING:
        holdPositionController(); // PID ACTIVE
        if (millis() - sequenceTimer >= PNEUMATIC_DELAY) {
          setMotorSpeed(0);
          state = STATE_IDLE;
          Serial.print(name); Serial.println(" Retract complete. Motor deactivated.");
        }
        break;

      // ================= LIFTING (TIME) =================
      case STATE_SEQ_TIME_LIFT_MOVING:
        setMotorSpeed(MAX_PWM); 
        if (millis() - sequenceTimer >= TIME_SEQUENCE_DURATION) {
          setPneumatic(true); 
          sequenceTimer = millis();
          state = STATE_SEQ_TIME_LIFT_HOLDING; // Uses new TIME holding state
          Serial.print(name); Serial.println(" 1500ms Lift time reached. Firing pneumatic & holding steady.");
        }
        break;

      case STATE_SEQ_TIME_LIFT_HOLDING:
        // PID IS BYPASSED HERE. Applying static power so it doesn't drop while locking.
        // holdPositionController(); 
        setMotorSpeed(GRAVITY_BASE_PWM); 
        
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
          Serial.print(name); Serial.println(" Pneumatic retracted. Lowering for 1500ms...");
        }
        break;

      case STATE_SEQ_TIME_RETRACT_MOVING:
        setMotorSpeed(-MAX_PWM); 
        if (millis() - sequenceTimer >= TIME_SEQUENCE_DURATION) {
          sequenceTimer = millis();
          state = STATE_SEQ_TIME_RETRACT_HOLDING; // Uses new TIME holding state
          Serial.print(name); Serial.println(" 1500ms Retract time reached. Waiting briefly.");
        }
        break;

      case STATE_SEQ_TIME_RETRACT_HOLDING:
        // PID IS BYPASSED HERE. 
        // holdPositionController(); 
        setMotorSpeed(0); // Gravity handles retracting downward, just stop the motor
        
        if (millis() - sequenceTimer >= PNEUMATIC_DELAY) {
          setMotorSpeed(0);
          state = STATE_IDLE;
          Serial.print(name); Serial.println(" Retract complete. Motor deactivated.");
        }
        break;
    }
  }
};

// Instantiate the Front and Back mechanisms
LiftMechanism frontLift = {"FRONT", 5, 8, FRONT_PNEUMATIC_PIN, &encFront};
LiftMechanism backLift  = {"BACK",  6, 7, BACK_PNEUMATIC_PIN,  &encBack};

// ==============================================================================
// Main Setup & Loop
// ==============================================================================
void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000); // Wait for Serial Monitor

  Serial.println("System Initializing...");

  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(1600); // 1.6 kHz is usually good for DC Motors

  frontLift.init();
  backLift.init();

  Serial.println("Ready. Commands:");
  Serial.println("M X Y, P X Y, SEQ LIFT, SEQ RETRACT, SEQ TIME LIFT, SEQ TIME RETRACT");
}

void loop() {
  // 1. Process Serial Commands
  if (Serial.available() > 0) {
    String input = Serial.readStringUntil('\n');
    input.trim();
    input.toUpperCase();

    if (input.startsWith("M")) {
      int frontCmd = input.substring(2, 3).toInt();
      int backCmd = input.substring(4, 5).toInt();
      
      if (frontCmd == 1) frontLift.startManual(MAX_PWM);
      else if (frontCmd == 0) frontLift.stopManual();
      
      if (backCmd == 1) backLift.startManual(MAX_PWM);
      else if (backCmd == 0) backLift.stopManual();
    } 
    else if (input.startsWith("P")) {
      int frontCmd = input.substring(2, 3).toInt();
      int backCmd = input.substring(4, 5).toInt();
      
      frontLift.setPneumatic(frontCmd == 1);
      backLift.setPneumatic(backCmd == 1);
      Serial.println("Pneumatics updated.");
    }
    
    // --- INDIVIDUAL ENCODER COMMANDS ---
    else if (input == "FRONT SEQ LIFT") frontLift.triggerLiftSequence();
    else if (input == "BACK SEQ LIFT") backLift.triggerLiftSequence();
    else if (input == "FRONT SEQ RETRACT") frontLift.triggerRetractSequence();
    else if (input == "BACK SEQ RETRACT") backLift.triggerRetractSequence();
    
    // --- INDIVIDUAL TIME COMMANDS ---
    else if (input == "FRONT SEQ TIME LIFT") frontLift.triggerTimeLiftSequence();
    else if (input == "BACK SEQ TIME LIFT") backLift.triggerTimeLiftSequence();
    else if (input == "FRONT SEQ TIME RETRACT") frontLift.triggerTimeRetractSequence();
    else if (input == "BACK SEQ TIME RETRACT") backLift.triggerTimeRetractSequence();

    // --- COMBINED ENCODER COMMANDS ---
    else if (input == "SEQ LIFT") {
      frontLift.triggerLiftSequence();
      backLift.triggerLiftSequence();
    }
    else if (input == "SEQ RETRACT") {
      frontLift.triggerRetractSequence();
      backLift.triggerRetractSequence();
    }

    // --- COMBINED TIME COMMANDS ---
    else if (input == "SEQ TIME LIFT") {
      frontLift.triggerTimeLiftSequence();
      backLift.triggerTimeLiftSequence();
    }
    else if (input == "SEQ TIME RETRACT") {
      frontLift.triggerTimeRetractSequence();
      backLift.triggerTimeRetractSequence();
    }
  }

  // 2. Continually Update State Machines
  frontLift.update();
  backLift.update();
}
