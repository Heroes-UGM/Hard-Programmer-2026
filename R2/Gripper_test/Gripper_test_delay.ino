#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// Initialize the PCA9685 driver on your custom I2C address (0x60)
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x60);

// Your Current Pin Definitions
#define M1A 11  
#define M1B 10
#define M2A 9  // Front Right
#define M2B 12
#define M3A 13  // Rear Left
#define M3B 8

void setup() {
  // Initialize Serial Monitor
  Serial.begin(115200);
  
  // Wait for Serial Monitor to open
  while (!Serial && millis() < 4000);

  pwm.begin();
  // Set the PWM oscillator frequency. Default is 25MHz.
  pwm.setOscillatorFrequency(27000000); 
  // Set PWM frequency to 1600 Hz (good for DC motors)
  pwm.setPWMFreq(1600);  

  // Ensure all motors are stopped on startup
  stopMotor(M1A, M1B);
  stopMotor(M2A, M2B);
  stopMotor(M3A, M3B); 

  Serial.println("--- System Ready ---");
  Serial.println("Send '1' to run Motor 1 (2.5s CW -> 2s Stop -> 2.5s CCW)");
  Serial.println("Send '2' to run Motor 2 (4.0s CW -> 2s Stop -> 4.0s CCW)");
}

void loop() {
  // Check if data is available in the Serial Monitor
  if (Serial.available() > 0) {
    char command = Serial.read();

    // Ignore line breaks, carriage returns, and spaces
    if (command == '\n' || command == '\r' || command == ' ') {
      return; 
    }

    // --- Sequence 1 ---
    if (command == '1') {
      Serial.println("=== Starting Motor 1 Sequence ===");
      
      Serial.println("M1: Running CW...");
      runMotorCW(M1A, M1B);
      delay(1600); // Run for 2.5 seconds
      
      Serial.println("Gripper buka..");
      stopMotor(M1A, M1B);

    }else if(command == '2'){  
      Serial.println("M1: Running CCW...");
      runMotorCCW(M1A, M1B);
      delay(2700); // Run for 2.5 seconds
      Serial.println("Gripper tutup...");
      stopMotor(M1A, M1B);

      Serial.println("M1: Sequence Complete.");
      stopMotor(M1A, M1B); // Ensure it stops at the end
    } 
    // --- Sequence 2 ---
    else if (command == '3') {
      Serial.println("=== Starting Motor 2 Sequence ===");
      
      Serial.println("M2: Running CW...");
      runMotorCW(M2A, M2B);
      delay(4000); // Run for 4 seconds
      
      Serial.println("Gripper Turun...");
      stopMotor(M2A, M2B);

    } else if (command == '4'){      
      Serial.println("M2: Running CCW...");
      runMotorCCW(M2A, M2B);
      delay(4000); // Run for 4 seconds
      Serial.println("M2: Gripper naik...");
      stopMotor(M2A, M2B);

      Serial.println("M2: Sequence Complete.");
      stopMotor(M2A, M2B); // Ensure it stops at the end
    } 
    
    else {
      Serial.println("Invalid command. Please send '1' or '2'.");
    }
  }
}

// --- Your Base Motor Control Functions ---

void runMotorCW(uint8_t pinA, uint8_t pinB) {
  // To turn CW, set IN1 High, IN2 Low
  pwm.setPWM(pinA, 0, 2048);
  pwm.setPWM(pinB, 0, 0);
}

void runMotorCCW(uint8_t pinA, uint8_t pinB) {
  // To turn CCW, set IN1 Low, IN2 High
  pwm.setPWM(pinA, 0, 0);
  pwm.setPWM(pinB, 0, 2048);
}

void stopMotor(uint8_t pinA, uint8_t pinB) {
  // Set IN1 and IN2 Low
  pwm.setPWM(pinA, 0, 0); // OFF
  pwm.setPWM(pinB, 0, 0); // OFF
}