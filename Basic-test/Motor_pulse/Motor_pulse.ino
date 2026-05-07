#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pca = Adafruit_PWMServoDriver(0x40);

// Your Current Pin Definitions
#define M1A 10 // Front Left
#define M1B 15
#define M2A 7  // Front Right
#define M2B 6
#define M3A 14// Rear Left
#define M3B 11
#define M4A 4  // Rear Right
#define M4B 9

// --- SAFETY SETTINGS ---
const int TEST_PWM = 800;    // Low speed (Max is 4095). Increase slightly if it hums but doesn't move.
const int PULSE_TIME = 500;  // Milliseconds to run before auto-stopping

void stopAllMotors() {
  pca.setPWM(M1A, 0, 0); pca.setPWM(M1B, 0, 0);
  pca.setPWM(M2A, 0, 0); pca.setPWM(M2B, 0, 0);
  pca.setPWM(M3A, 0, 0); pca.setPWM(M3B, 0, 0);
  pca.setPWM(M4A, 0, 0); pca.setPWM(M4B, 0, 0);
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(400000);

  pca.begin();
  pca.setPWMFreq(1600);
  
  // Guarantee everything is off on boot
  stopAllMotors();

  delay(2000);
  Serial.println("=========================================");
  Serial.println("    SAFE MOTOR PULSE TESTER READY");
  Serial.println("=========================================");
  Serial.println("Type a number and press Enter:");
  Serial.println("  1 -> Pulse Front Left  (M1) FORWARD");
  Serial.println("  2 -> Pulse Front Right (M2) FORWARD");
  Serial.println("  3 -> Pulse Rear Left   (M3) FORWARD");
  Serial.println("  4 -> Pulse Rear Right  (M4) FORWARD");
  Serial.println("  0 -> EMERGENCY STOP ALL");
  Serial.println("=========================================");
}

void pulseMotor(uint8_t pinA, uint8_t pinB, String motorName) {
  Serial.print("Pulsing ");
  Serial.print(motorName);
  Serial.println("... Watch the wheel!");

  // Drive "Forward"
  pca.setPWM(pinA, 0, TEST_PWM);
  pca.setPWM(pinB, 0, 0);
  
  // Wait half a second
  delay(PULSE_TIME);
  
  // Hard Stop
  pca.setPWM(pinA, 0, 0);
  pca.setPWM(pinB, 0, 0);
  
  Serial.println("STOPPED. Did it move Forward? If backward, swap its A/B pins in the code.");
  Serial.println("-----------------------------------------");
}

void loop() {
  if (Serial.available()) {
    char cmd = Serial.read();
    
    switch (cmd) {
      case '1': pulseMotor(M1A, M1B, "Front Left (M1)"); break;
      case '2': pulseMotor(M2A, M2B, "Front Right (M2)"); break;
      case '3': pulseMotor(M3A, M3B, "Rear Left (M3)"); break;
      case '4': pulseMotor(M4A, M4B, "Rear Right (M4)"); break;
      
      case '0': 
      case ' ': // Spacebar also works as emergency stop
        stopAllMotors(); 
        Serial.println("EMERGENCY STOP TRIGGERED."); 
        break;
    }
    digitalWrite(LED_BUILTIN, HIGH);
  }
}