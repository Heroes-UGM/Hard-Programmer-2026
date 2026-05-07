#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x60);

// Current Pin Definitions for DC Motors
#define M1A 11  // Arm Motor
#define M1B 10
#define M2A 12  // Gripper Motor
#define M2B 9
#define M3A 13  // Rear Left (Unused in this sequence)
#define M3B 8

// --- ASME Servo Settings ---
#define ASME_SERVO_PIN 2

// Servo pulse ranges for 50Hz (20ms period / 4096 steps)
// Adjust these if your ASME servo doesn't reach full 0 or 180 degrees
#define SERVOMIN  102 // Minimum pulse length count (roughly 500us)
#define SERVOMAX  512 // Maximum pulse length count (roughly 2500us)
#define MAX_ANGLE 180 // Max degree range of your servo

// Variables for time calculation
unsigned long startTime = 0;
bool isMotor1Running = false;
bool isMotor2Running = false;

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 4000);

  Serial.println("Initializing PCA9685...");
  
  pwm.begin();
  pwm.setOscillatorFrequency(27000000); 
  
  // CRITICAL: Must be 50Hz for the Servo to work! 
  // (DC motors will also run at 50Hz and may hum/buzz, which is normal)
  pwm.setPWMFreq(50);  

  // Ensure DC motors are stopped on startup
  stopMotor(M1A, M1B);
  stopMotor(M2A, M2B);
  stopMotor(M3A, M3B);
  
  // Center the ASME servo at startup (90 degrees)
  setServoAngle(ASME_SERVO_PIN, 0);
  
  Serial.println("--- Box Gripper System Ready ---");
  Serial.println("Send 's' for Auto Pick-Up Sequence");
  Serial.println("--- Manual Arm (M1) ---");
  Serial.println("1: CW | 2: CCW | 0: Stop");
  Serial.println("--- Manual Grip (M2) ---");
  Serial.println("4: CW | 5: CCW | 3: Stop");
  Serial.println("--- Manual ASME Servo ---");
  Serial.println("Type 'a' followed by angle (e.g., 'a45' or 'a180')");
}

void loop() {
  if (Serial.available() > 0) {
    char command = Serial.read();

    if (command == '\n' || command == '\r' || command == ' ') {
      return; 
    }

    // --- AUTOMATED SEQUENCE ---
    if (command == 's' || command == 'S') {
      Serial.println("=== Starting Box Pick-Up Sequence ===");
      
      Serial.println("ASME Servo: Moving to 90 degrees...");
      setServoAngle(ASME_SERVO_PIN, 90);
      delay(500);

      Serial.println("M2 (Grip): Opening...");
      runMotorCW(M2A, M2B);
      delay(1050); 
      stopMotor(M2A, M2B);
      delay(500);
      
      Serial.println("M1 (Arm): Lowering...");
      runMotorCCW(M1A, M1B);
      delay(2000); 
      stopMotor(M1A, M1B);
      delay(500);
      
      Serial.println("M2 (Grip): Closing (Grabbing Box)...");
      runMotorCCW(M2A, M2B);
      delay(950); 
      stopMotor(M2A, M2B);
      delay(250);
      
      Serial.println("M1 (Arm): Raising...");
      runMotorCW(M1A, M1B);
      delay(2000); 
      stopMotor(M1A, M1B);

      Serial.println("ASME Servo: Delivering to 180 degrees...");
      setServoAngle(ASME_SERVO_PIN, 180);
      delay(1000);
      
      Serial.println("=== Sequence Complete ===");
    }
    
    // --- MANUAL ARM CONTROL (M1) ---
    else if (command == '1') {
      if (!isMotor1Running) { startTime = millis(); isMotor1Running = true; }
      runMotorCW(M1A, M1B);
      Serial.println("M1 Arm: Clockwise (CW)");
    } 
    else if (command == '2') {
      if (!isMotor1Running) { startTime = millis(); isMotor1Running = true; }
      runMotorCCW(M1A, M1B);
      Serial.println("M1 Arm: Counter-Clockwise (CCW)");
    } 
    else if (command == '0') {
      stopMotor(M1A, M1B);
      if (isMotor1Running) {
        Serial.print("M1 Arm: Stopped. | Run Time: ");
        Serial.print(millis() - startTime);
        Serial.println(" ms");
        isMotor1Running = false; 
      }
    }
    
    // --- MANUAL GRIPPER CONTROL (M2) ---
    else if (command == '4') {
      if (!isMotor2Running) { startTime = millis(); isMotor2Running = true; }
      runMotorCW(M2A, M2B);
      Serial.println("M2 Grip: Clockwise (CW)");
    } 
    else if (command == '5') {
      if (!isMotor2Running) { startTime = millis(); isMotor2Running = true; }
      runMotorCCW(M2A, M2B);
      Serial.println("M2 Grip: Counter-Clockwise (CCW)");
    } 
    else if (command == '3') {
      stopMotor(M2A, M2B);
      if (isMotor2Running) {
        Serial.print("M2 Grip: Stopped. | Run Time: ");
        Serial.print(millis() - startTime);
        Serial.println(" ms");
        isMotor2Running = false; 
      }
    } 
    
    // --- MANUAL ASME SERVO DEGREE CONTROL ---
    else if (command == 'a' || command == 'A') {
      int targetAngle = Serial.parseInt(); // Reads the numbers sent immediately after 'a'
      
      // Constrain the input so it doesn't try to break the servo
      targetAngle = constrain(targetAngle, 0, MAX_ANGLE);
      
      setServoAngle(ASME_SERVO_PIN, targetAngle);
      
      Serial.print("ASME Servo: Moved to ");
      Serial.print(targetAngle);
      Serial.println(" degrees.");
    }
    
    else {
      Serial.println("Invalid command.");
    }
  }
}

// --- Servo Degree Conversion Function ---

void setServoAngle(uint8_t pin, int angle) {
  // Map the degree value (0 to 180) to the PCA9685 pulse lengths
  uint16_t pulselen = map(angle, 0, MAX_ANGLE, SERVOMIN, SERVOMAX);
  pwm.setPWM(pin, 0, pulselen);
}

// --- DC Motor Control Functions ---

void runMotorCW(uint8_t pinA, uint8_t pinB) {
  pwm.setPWM(pinA, 0, 4095); // FULL ON
  pwm.setPWM(pinB, 0, 0);    // OFF
}

void runMotorCCW(uint8_t pinA, uint8_t pinB) {
  pwm.setPWM(pinA, 0, 0);    // OFF
  pwm.setPWM(pinB, 0, 4095); // FULL ON
}

void stopMotor(uint8_t pinA, uint8_t pinB) {
  pwm.setPWM(pinA, 0, 0); // OFF
  pwm.setPWM(pinB, 0, 0); // OFF
}