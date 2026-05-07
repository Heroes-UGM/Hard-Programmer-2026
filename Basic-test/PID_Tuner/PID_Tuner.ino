#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <Encoder.h>

/* =========================================================
   ================= HARDWARE CONFIG =======================
   ========================================================= */
Adafruit_PWMServoDriver pca40 = Adafruit_PWMServoDriver(0x40);

#define M1A 11  // FL
#define M1B 14
#define M2A 8   // FR
#define M2B 5
#define M3A 4  // RL
#define M3B 9
#define M4A 13   // RR
#define M4B 12

Encoder encM1(11, 10); // FL 
Encoder encM2(8, 9);   // FR 
Encoder encM4(6, 7);   // RL 
Encoder encM3(5, 4);   // RR 

const float MOTOR_PPR = 7.0;
const float GEAR_RATIO = 19.2;
const float MTICKS_PER_REV = (MOTOR_PPR * 4.0) * GEAR_RATIO; 

const float MAX_RPM = 390.0; // Your newly discovered physical limit!
const int MAX_PWM = 4095;
const int INTERVAL = 20; 

unsigned long lastTime = 0;
long lastPos[4] = {0, 0, 0, 0};
float currentRPM[4] = {0, 0, 0, 0};
float outRPM[4] = {0, 0, 0, 0};

bool isRawMode = true; 
int targetPWM = 0; 
float targetRPM = 0.0;

// Starting at Zero for you to tune!
float Kp = 0.0, Ki = 0.0, Kd = 0.0;
float prevErr[4] = {0}, integral[4] = {0};

void setup() {
  Serial.begin(115200);
  Wire.begin(); Wire.setClock(400000); 
  pca40.begin(); pca40.setPWMFreq(1600);
  stopAllMotors();
  
  Serial.println("--- LIVE PID TUNING READY ---");
}

void readEncodersAndCalculateRPM() {
  unsigned long now = millis();
  float dt = now - lastTime;
  
  if (dt >= INTERVAL) {
    long pos[4] = {encM1.read(), encM2.read(), encM3.read(), encM4.read()};
    for (int i = 0; i < 4; i++) {
      long delta = pos[i] - lastPos[i];
      float rawRPM = ((float)delta / MTICKS_PER_REV) * (60000.0 / dt);
      currentRPM[i] = (0.7 * currentRPM[i]) + (0.3 * rawRPM);
      lastPos[i] = pos[i];
    }
    lastTime = now;
  }
}

void pidCalculation() {
  float dt = INTERVAL / 1000.0;
  for (int i = 0; i < 4; i++) {
    if (targetRPM == 0) {
      outRPM[i] = 0; integral[i] = 0; prevErr[i] = 0;
      continue;
    }
    float err = targetRPM - currentRPM[i];
    integral[i] += err * dt;
    integral[i] = constrain(integral[i], -200, 200); 
    
    float derivative = (err - prevErr[i]) / dt;
    
    outRPM[i] = targetRPM + (Kp * err) + (Ki * integral[i]) + (Kd * derivative);
    prevErr[i] = err;
    outRPM[i] = constrain(outRPM[i], -MAX_RPM, MAX_RPM);
  }
}

int rpmToPWM(float rpm) { 
  if (abs(rpm) < 1.0) return 0; 
  int MIN_PWM_TO_MOVE = 80; 
  int pwm = map(abs(rpm), 0, MAX_RPM, MIN_PWM_TO_MOVE, MAX_PWM);
  return constrain(pwm, 0, MAX_PWM);
}

void driveMotor(uint8_t chA, uint8_t chB, float rpm, bool raw) {
  int pwm = raw ? abs(rpm) : rpmToPWM(rpm);
  if (rpm > 0)      { pca40.setPWM(chA, 0, pwm); pca40.setPWM(chB, 0, 0); } 
  else if (rpm < 0) { pca40.setPWM(chA, 0, 0);   pca40.setPWM(chB, 0, pwm); } 
  else              { pca40.setPWM(chA, 0, 0);   pca40.setPWM(chB, 0, 0); }
}

void outputMotors() {
  if (isRawMode) {
    driveMotor(M1A, M1B, targetPWM, true); driveMotor(M2A, M2B, targetPWM, true);
    driveMotor(M3A, M3B, targetPWM, true); driveMotor(M4A, M4B, targetPWM, true);
  } else {
    driveMotor(M1A, M1B, outRPM[0], false); driveMotor(M2A, M2B, outRPM[1], false);
    driveMotor(M3A, M3B, outRPM[2], false); driveMotor(M4A, M4B, outRPM[3], false);
  }
}

void stopAllMotors() {
  targetPWM = 0; targetRPM = 0;
  pca40.setPWM(M1A, 0, 0); pca40.setPWM(M1B, 0, 0);
  pca40.setPWM(M2A, 0, 0); pca40.setPWM(M2B, 0, 0);
  pca40.setPWM(M3A, 0, 0); pca40.setPWM(M3B, 0, 0);
  pca40.setPWM(M4A, 0, 0); pca40.setPWM(M4B, 0, 0);
}

void readInput() {
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    line.trim(); line.toUpperCase();
    
    if (line.startsWith("RPM ")) {
      isRawMode = false;
      targetRPM = line.substring(4).toFloat();
      for(int i=0; i<4; i++) { integral[i] = 0; prevErr[i] = 0; }
    }
    else if (line.startsWith("P")) {
      // Parses P<Kp>/<Ki>/<Kd>
      String pStr = line.substring(1);
      int s1 = pStr.indexOf('/');
      int s2 = pStr.lastIndexOf('/');
      if (s1 > 0 && s2 > s1) {
        Kp = pStr.substring(0, s1).toFloat();
        Ki = pStr.substring(s1 + 1, s2).toFloat();
        Kd = pStr.substring(s2 + 1).toFloat();
        for(int i=0; i<4; i++) { integral[i] = 0; prevErr[i] = 0; } // Reset integrals
      }
    }
    else if (line == "S") {
      stopAllMotors();
    }
  }
}

void printData() {
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint >= 20) { // Fast 50Hz printing for smooth graphs
    lastPrint = millis();
    if (!isRawMode) {
      // Formatted perfectly for the Arduino Serial Plotter
      Serial.printf("Target:%.1f, FL:%.1f, FR:%.1f, RL:%.1f, RR:%.1f\n", 
                    targetRPM, currentRPM[0], currentRPM[1], currentRPM[2], currentRPM[3]);
    }
  }
}

void loop() {
  readEncodersAndCalculateRPM();
  readInput();
  if (!isRawMode) pidCalculation();
  outputMotors();
  printData();
}