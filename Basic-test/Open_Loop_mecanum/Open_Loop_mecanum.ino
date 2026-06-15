#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pca = Adafruit_PWMServoDriver(0x40);

// Motor Pins (PCA9685)
#define M1A 12 // Front Left
#define M1B 13
#define M2A 7  // Front Right
#define M2B 6
#define M3A 14// Rear Right
#define M3B 11
#define M4A 5  // Rear Left
#define M4B 8

// Robot Geometry
float L = 0.21;
float W = 0.29;
float R = L + W;
float MotorR = 0.05; // 5cm wheel radius

// Kinematic & Motor Constants
const float MAX_RPM = 425.0;
const int MAX_PWM = 2000;

// We need a calibration factor because Open-Loop PWM to RPM isn't perfect.
// If the robot moves too far, lower this number. If it moves too short, increase it.
float RPM_TO_PWM_FACTOR = (float)MAX_PWM / MAX_RPM;

// ---------------------------------------------------------

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(400000);

  pca.begin();
  pca.setPWMFreq(1600);

  stopAllMotors();

  delay(1000);
  Serial.println("=========================================");
  Serial.println("--- OPEN-LOOP KINEMATICS AIR TEST ---");
  Serial.println("Commands:");
  Serial.println("  F 0.1 -> Forward 0.1 meters");
  Serial.println("  B 0.1 -> Backward 0.1 meters");
  Serial.println("  R 0.1 -> Strafe Right 0.1 meters");
  Serial.println("  L 0.1 -> Strafe Left 0.1 meters");
  Serial.println("  T 90  -> Turn Right 90 degrees");
  Serial.println("  S     -> STOP ALL MOTORS");
  Serial.println("=========================================");
}

void loop() {
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    line.trim();
    line.toUpperCase();
    if (line.length() < 1) return;

    char cmd = line.charAt(0);
    float val = line.substring(1).toFloat();

    if (cmd == 'S') {
      stopAllMotors();
      Serial.println("[CMD] STOPPED");
      return;
    }

    // Default test speed: 0.2 meters per second
    float test_speed_m_s = 0.7; 
    
    float vx = 0; // m/s
    float vy = 0; // m/s
    float wz = 0; // rad/s
    float timeToRun = 0; // seconds

    switch (cmd) {
      case 'F': // Forward
        vy = test_speed_m_s;
        timeToRun = val / test_speed_m_s;
        Serial.printf("[CMD] Forward %.2f m\n", val);
        break;
      
      case 'B': // Backward
        vy = -test_speed_m_s;
        timeToRun = val / test_speed_m_s;
        Serial.printf("[CMD] Backward %.2f m\n", val);
        break;

      case 'R': // Strafe Right
        vx = test_speed_m_s;
        timeToRun = val / test_speed_m_s;
        Serial.printf("[CMD] Strafe Right %.2f m\n", val);
        break;

      case 'L': // Strafe Left
        vx = -test_speed_m_s;
        timeToRun = val / test_speed_m_s;
        Serial.printf("[CMD] Strafe Left %.2f m\n", val);
        break;

      case 'T':{ // Turn Degrees
        wz = 1.0; // test rotation speed: 1.0 rad/s
        float radsToTurn = val * (PI / 180.0);
        timeToRun = radsToTurn / wz;
        Serial.printf("[CMD] Turn %.1f Deg\n", val);
        break;
      }
      default:
        Serial.println("[ERR] Unknown Command");
        return;
    }

    // Execute the movement
    runOpenLoopKinematics(vx, vy, wz, timeToRun);
  }
}

// ---------------------------------------------------------
// Translates required field vectors (vx, vy, wz) into wheel speeds, 
// runs the motors for the required time, then stops.
// ---------------------------------------------------------
void runOpenLoopKinematics(float vx, float vy, float wz, float durationSeconds) {
  
  // Inverse Kinematics Formula (Output is radians per second per wheel)
  // v_wheel = (1/R_wheel) * (Vy +/- Vx +/- (L+W)*Wz)
  float rad_FL = (vy + vx + R*wz) / MotorR;
  float rad_FR = (vy - vx - R*wz) / MotorR;
  float rad_RL = (vy - vx + R*wz) / MotorR;
  float rad_RR = (vy + vx - R*wz) / MotorR;

  // Convert Radians/Second to RPM
  float rpm1 = rad_FL * (60.0 / (2.0 * PI));
  float rpm2 = rad_FR * (60.0 / (2.0 * PI));
  float rpm3 = rad_RL * (60.0 / (2.0 * PI));
  float rpm4 = rad_RR * (60.0 / (2.0 * PI));

  Serial.printf("  -> Calculated Targets (RPM): FL:%.1f FR:%.1f RL:%.1f RR:%.1f\n", rpm1, rpm2, rpm3, rpm4);
  Serial.printf("  -> Running for %.3f seconds...\n", durationSeconds);

  // Drive the motors
  driveMotor(M1A, M1B, rpm1);
  driveMotor(M2A, M2B, rpm2);
  driveMotor(M3A, M3B, rpm3);
  driveMotor(M4A, M4B, rpm4);

  // Wait for the required distance to be covered
  delay(durationSeconds * 1000.0);

  // Stop
  stopAllMotors();
  Serial.println("  -> Complete.");
  Serial.println("-----------------------------------------");
}

// ---------------------------------------------------------
// Low Level Motor Control
// ---------------------------------------------------------
void driveMotor(uint8_t chA, uint8_t chB, float rpmTarget) {
  // Constrain RPM to safe hardware limits
  rpmTarget = constrain(rpmTarget, -MAX_RPM, MAX_RPM);
  
  // Calculate Open-Loop PWM. 
  // NOTE: In the real world, a PWM of 500 does not perfectly equal 500 RPM, 
  // but this linear approximation is sufficient for an air test.
  int pwm = abs(rpmTarget) * RPM_TO_PWM_FACTOR;
  pwm = constrain(pwm, 0, MAX_PWM);

  if (rpmTarget > 0) {
    pca.setPWM(chA, 0, pwm);
    pca.setPWM(chB, 0, 0);
  } else if (rpmTarget < 0) {
    pca.setPWM(chA, 0, 0);
    pca.setPWM(chB, 0, pwm);
  } else {
    pca.setPWM(chA, 0, 0);
    pca.setPWM(chB, 0, 0);
  }
}

void stopAllMotors() {
  pca.setPWM(M1A, 0, 0); pca.setPWM(M1B, 0, 0);
  pca.setPWM(M2A, 0, 0); pca.setPWM(M2B, 0, 0);
  pca.setPWM(M3A, 0, 0); pca.setPWM(M3B, 0, 0);
  pca.setPWM(M4A, 0, 0); pca.setPWM(M4B, 0, 0);
}