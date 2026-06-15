#include <Arduino.h>

/* =========================================================
   ================= NATIVE HARDWARE CONFIG =================
   ========================================================= */
// Native Pico GPIO Pins mapped to O-Mode Configuration
#define M1_CW   21  // Motor 1: Front Left (FL)
#define M1_CCW  27
#define M2_CW   26  // Motor 2: Front Right (FR)
#define M2_CCW  22
#define M3_CW   7   // Motor 3: Rear Right (RR) <-- O-Mode Hardware
#define M3_CCW  19
#define M4_CW   16  // Motor 4: Rear Left (RL)  <-- O-Mode Hardware
#define M4_CCW  17

// =====================
// UART ENCODER BUFFER STRUCTURE
// =====================
struct __attribute__((packed)) EncoderData {
  int32_t c1; int32_t c2; int32_t c3; int32_t c4;
};

// Position Tracking Registers (Direct 1:1 with Motors)
long lastPos[4] = {0, 0, 0, 0};
volatile long rawPos[4] = {0, 0, 0, 0};

const float MOTOR_PPR = 7.0;
const float GEAR_RATIO = 19.2;
const float MTICKS_PER_REV = (MOTOR_PPR * 4.0) * GEAR_RATIO; 

const float MAX_RPM = 380.0; 
const int MAX_PWM = 200;     // 8-bit Pico Native PWM Limit
const int INTERVAL = 20; 

unsigned long lastTime = 0;
float currentRPM[4] = {0, 0, 0, 0};
float outRPM[4] = {0, 0, 0, 0};

bool isRawMode = true; 
int targetPWM = 0; 
float targetRPM = 0.0;

// INDEPENDENT PID ARRAYS (0:M1, 1:M2, 2:M3, 3:M4)
float Kp[4] = {0.0, 0.0, 0.0, 0.0};
float Ki[4] = {0.0, 0.0, 0.0, 0.0};
float Kd[4] = {0.0, 0.0, 0.0, 0.0};

float prevErr[4] = {0}, integral[4] = {0};

void stopAllMotors() {
  targetPWM = 0; targetRPM = 0;
  analogWrite(M1_CW, 0); analogWrite(M1_CCW, 0);
  analogWrite(M2_CW, 0); analogWrite(M2_CCW, 0);
  analogWrite(M3_CW, 0); analogWrite(M3_CCW, 0);
  analogWrite(M4_CW, 0); analogWrite(M4_CCW, 0);
}

void setup() {
  Serial.begin(115200);
  
  // Hardware UART Serial2 Setup (GP4 and GP5)
  Serial2.setRX(5);
  Serial2.setTX(4);
  Serial2.begin(115200);
  Serial2.setTimeout(2);
  
  // Native Pico PWM Configuration
  analogWriteRange(256);     // 0 - 255 Range
  analogWriteFreq(20000);    // 20kHz Silent Frequency
  
  // Pin Mode Configurations
  pinMode(M1_CW, OUTPUT);  pinMode(M1_CCW, OUTPUT);
  pinMode(M2_CW, OUTPUT);  pinMode(M2_CCW, OUTPUT);
  pinMode(M3_CW, OUTPUT);  pinMode(M3_CCW, OUTPUT);
  pinMode(M4_CW, OUTPUT);  pinMode(M4_CCW, OUTPUT);

  stopAllMotors();
  
  Serial.println("--- PICO MECANUM O-MODE (1:1 HARDWARE) TUNER ---");
  Serial.println("Commands Layout:");
  Serial.println("  RPM <val>               -> Set target RPM");
  Serial.println("  P<index>/<P>/<I>/<D>    -> Tune M1(0), M2(1), M3(2), M4(3)");
  Serial.println("  PA/<P>/<I>/<D>          -> Tune ALL motors simultaneously");
  Serial.println("  S                       -> Emergency Stop");
}

// ==========================================
// UART ENCODER PARSING (1:1 HARDWARE MAPPING)
// ==========================================
void processRawEncoderBuffer() {
  if (Serial2.available() >= sizeof(EncoderData) + 1) {
    if (Serial2.peek() == 0xAA) {
      Serial2.read(); // Drop header byte
      
      EncoderData enc;
      Serial2.readBytes((byte*)&enc, sizeof(EncoderData));

      // Direct straight-through mapping
      rawPos[0] = enc.c1; // Motor 1 (FL)
      rawPos[1] = enc.c2; // Motor 2 (FR)
      rawPos[2] = enc.c3; // Motor 3 (RR)
      rawPos[3] = enc.c4; // Motor 4 (RL)

      while (Serial2.available() > 0) {
        Serial2.read();
      }
    } else {
      Serial2.read(); 
    }
  }
}

void readEncodersAndCalculateRPM() {
  unsigned long now = millis();
  float dt = now - lastTime;
  
  if (dt >= INTERVAL) {
    for (int i = 0; i < 4; i++) {
      long delta = rawPos[i] - lastPos[i];
      float rawRPM = ((float)delta / MTICKS_PER_REV) * (60000.0 / dt);
      
      // Low pass filter
      currentRPM[i] = (0.7 * currentRPM[i]) + (0.3 * rawRPM);
      lastPos[i] = rawPos[i];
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
    integral[i] = constrain(integral[i], -500, 500); 
    
    float derivative = (err - prevErr[i]) / dt;
    
    outRPM[i] = targetRPM + (Kp[i] * err) + (Ki[i] * integral[i]) + (Kd[i] * derivative);
    prevErr[i] = err;
    outRPM[i] = constrain(outRPM[i], -MAX_RPM, MAX_RPM);
  }
}

int rpmToPWM(float rpm) { 
  if (abs(rpm) < 1.0) return 0; 
  int MIN_PWM_TO_MOVE = 10; 
  int pwm = map(abs(rpm), 0, MAX_RPM, MIN_PWM_TO_MOVE, MAX_PWM);
  return constrain(pwm, 0, MAX_PWM);
}

void driveMotor(uint8_t pinCW, uint8_t pinCCW, float rpm, bool raw) {
  int pwm = raw ? abs(rpm) : rpmToPWM(rpm);
  if (rpm > 2)      { analogWrite(pinCW, pwm); analogWrite(pinCCW, 0); } 
  else if (rpm < -2) { analogWrite(pinCW, 0);   analogWrite(pinCCW, pwm); } 
  else              { analogWrite(pinCW, 0);   analogWrite(pinCCW, 0); }
}

void outputMotors() {
  if (isRawMode) {
    driveMotor(M1_CW, M1_CCW, targetPWM, true); 
    driveMotor(M2_CW, M2_CCW, targetPWM, true);
    driveMotor(M3_CW, M3_CCW, targetPWM, true); 
    driveMotor(M4_CW, M4_CCW, targetPWM, true);
  } else {
    // 1:1 hardware driving
    driveMotor(M1_CW, M1_CCW, outRPM[0], false); // Motor 1
    driveMotor(M2_CW, M2_CCW, outRPM[1], false); // Motor 2
    driveMotor(M3_CW, M3_CCW, outRPM[2], false); // Motor 3
    driveMotor(M4_CW, M4_CCW, outRPM[3], false); // Motor 4
  }
}

void readInput() {
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    line.trim(); line.toUpperCase();
    
    if (line.startsWith("RPM ")) {
      isRawMode = false;
      targetRPM = line.substring(4).toFloat();
      for(int i = 0; i < 4; i++) { integral[i] = 0; prevErr[i] = 0; }
    }
    else if (line.startsWith("P")) {
      int firstSlash = line.indexOf('/');
      if (firstSlash > 1) {
        String targetMotor = line.substring(1, firstSlash);
        String tuningGains = line.substring(firstSlash + 1);
        
        int s1 = tuningGains.indexOf('/');
        int s2 = tuningGains.lastIndexOf('/');
        
        if (s1 > 0 && s2 > s1) {
          float pVal = tuningGains.substring(0, s1).toFloat();
          float iVal = tuningGains.substring(s1 + 1, s2).toFloat();
          float dVal = tuningGains.substring(s2 + 1).toFloat();
          
          if (targetMotor == "A") {
            for (int m = 0; m < 4; m++) {
              Kp[m] = pVal; Ki[m] = iVal; Kd[m] = dVal;
              integral[m] = 0; prevErr[m] = 0;
            }
            Serial.printf("[OK] ALL Motors -> Kp:%.2f Ki:%.2f Kd:%.2f\n", pVal, iVal, dVal);
          } else {
            int mIdx = targetMotor.toInt();
            if (mIdx >= 0 && mIdx < 4) {
              Kp[mIdx] = pVal; Ki[mIdx] = iVal; Kd[mIdx] = dVal;
              integral[mIdx] = 0; prevErr[mIdx] = 0;
              // Add a helper string to remind you which wheel you just tuned
              String wheelName = (mIdx==0)?"FL":(mIdx==1)?"FR":(mIdx==2)?"RR":"RL";
              Serial.printf("[OK] Motor %d (%s) -> Kp:%.2f Ki:%.2f Kd:%.2f\n", mIdx + 1, wheelName.c_str(), pVal, iVal, dVal);
            }
          }
        }
      }
    }
    else if (line == "S") {
      stopAllMotors();
      isRawMode = true;
      Serial.println("[STOP] All motors halted.");
    }
  }
}

void printData() {
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint >= 20) { 
    lastPrint = millis();
    if (!isRawMode) {
      // Re-ordered Plotter output to keep Standard Kinematics (FL, FR, RL, RR) visually,
      // but explicitly referencing the correct Array Index (0, 1, 3, 2).
      Serial.printf("Target:%.1f,FL_M1:%.1f,FR_M2:%.1f,RL_M4:%.1f,RR_M3:%.1f\n", 
                    targetRPM, 
                    currentRPM[0], // M1
                    currentRPM[1], // M2
                    currentRPM[3], // M4 (RL)
                    currentRPM[2]  // M3 (RR)
                   );
    }
  }
}

void loop() {
  processRawEncoderBuffer();
  readEncodersAndCalculateRPM();
  readInput();
  if (!isRawMode) pidCalculation();
  outputMotors();
  printData();
}