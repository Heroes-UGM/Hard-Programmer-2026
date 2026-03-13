#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <Encoder.h>

/* =========================================================
   ================= MOTOR (PCA9685) =======================
   ========================================================= */
Adafruit_PWMServoDriver pca40 = Adafruit_PWMServoDriver(0x40);
Adafruit_PWMServoDriver pca60 = Adafruit_PWMServoDriver(0x60);

#define M1A 6 // Front Left
#define M1B 7
#define M2A 8 // front right
#define M2B 5
#define M4A 4 // Rear right
#define M4B 9
#define M3A 12 // rear left
#define M3B 13

Encoder encM1(10, 11); 
Encoder encM2(9, 8);   
Encoder encM4(4, 5);   
Encoder encM3(7, 6);   

// Motor Specs
const float MOTOR_PPR   = 7.0;
const float GEAR_RATIO  = 19.2;
const float TICKS_PER_REV = (MOTOR_PPR * 4.0) * GEAR_RATIO;

unsigned long lastTime = 0;
long lastPosition = 0;
const int INTERVAL = 20; // ms

// Robot geometry 
float L = 0.21; // meter
float W = 0.29; // meter
float R = 0.05; // meter

// Robot velocity input (-500 to 500)
float Vx = 0; // Percent -100% until +100% based on maximum rpm
float Vy = 0; // Percent -100% until +100% based on maximum rpm
float Wz = 0; // Percent -100% until +100% based on maximum rpm

int frontPneumaticState = 0;
int backPneumaticState  = 0;

float Kp = 1.2;
float Ki = 0.0;
float Kd = 0.0;

// Wheel speeds (RPM target)
float w1, w2, w3, w4;

const float MAX_RPM = 500;
const int MAX_PWM = 4095;

// Encoder state
long lastPosM1 = 0;
long lastPosM2 = 0;
long lastPosM3 = 0;
long lastPosM4 = 0;

float rpmM1 = 0;
float rpmM2 = 0;
float rpmM3 = 0;
float rpmM4 = 0;

unsigned long lastEncoderTime = 0;

/* =========================================================
   ================= PID CONTROL ===========================
   ========================================================= */

float err1, err2, err3, err4;
float prevErr1 = 0, prevErr2 = 0, prevErr3 = 0, prevErr4 = 0;
float integral1 = 0, integral2 = 0, integral3 = 0, integral4 = 0;
float pwm1 = 0, pwm2 = 0, pwm3 = 0, pwm4 = 0;

// input example

unsigned long movementTimer = 0;
const unsigned long movementInterval = 5000; // 5 seconds
const unsigned long waitInterval = 3000;   // stop for 1 second
int movementStep = 0;
bool waiting = false;
int buffer = 0;

const int frontPneumatic = 20;
const int backPneumatic  = 21;

unsigned long sequenceTimer = 0;
int sequenceStep = 0;

void setup()
{
  Serial.begin(115200);
  Serial.setTimeout(10);

  Wire.begin();
  Wire.setClock(400000);

  pca40.begin();
  pca60.begin();

  pca40.setPWMFreq(1600);
  pca60.setPWMFreq(1600);

  pinMode(frontPneumatic, OUTPUT);
  pinMode(backPneumatic, OUTPUT);
}

void loop()
{
  readEncoder();
  readInput();
  mecanumControl();
  pidCalculation();
  outputMotors();
  printData();
  delay(10);
}

void inverseKinematics(float Vx, float Vy, float Wz)
{
  float A = L + W;

  // +Vy = forward
  // +Vx = right
  // +Wz = clockwise

  w1 = (Vy + Vx + A*Wz);
  w2 = (Vy - Vx - A*Wz);
  w3 = (Vy + Vx - A*Wz);
  w4 = (Vy - Vx + A*Wz);
}

void normalizeWheels()
{
  float maxVal = max(max(abs(w1), abs(w2)), max(abs(w3), abs(w4)));

  if (maxVal > 1.0)
  {
    w1 /= maxVal;
    w2 /= maxVal;
    w3 /= maxVal;
    w4 /= maxVal;
  }
}

void scaleToRPM()
{
  w1 *= MAX_RPM;
  w2 *= MAX_RPM;
  w3 *= MAX_RPM;
  w4 *= MAX_RPM;
}

void applyInputScaling()
{
  // convert percent → normalized -1 to 1
  Vx /= 100.0;
  Vy /= 100.0;
  Wz /= 100.0;
}

void mecanumControl()
{
  float vx = Vx / 100.0;
  float vy = Vy / 100.0;
  float wz = Wz / 100.0;

  inverseKinematics(vx, vy, wz);
  normalizeWheels();
  scaleToRPM();
}

void printData()
{
  Serial.print("FrontP: ");
  Serial.print(frontPneumaticState);
  Serial.print("  BackP: ");
  Serial.print(backPneumaticState);

  Serial.print("   |   ");

  Serial.print("Vx: ");
  Serial.print(Vx);
  Serial.print("  Vy: ");
  Serial.print(Vy);
  Serial.print("  Wz: ");
  Serial.print(Wz);

  Serial.print("   |   ");

  Serial.print("W1: ");
  Serial.print(w1);
  Serial.print("  W2: ");
  Serial.print(w2);
  Serial.print("  W3: ");
  Serial.print(w3);
  Serial.print("  W4: ");
  Serial.print(w4);

  Serial.print("   |   ");

  Serial.print("RPM1: ");
  Serial.print(rpmM1);
  Serial.print("\tRPM2: ");
  Serial.print(rpmM2);
  Serial.print("\tRPM3: ");
  Serial.print(rpmM3);
  Serial.print("\tRPM4: ");
  Serial.print(rpmM4);

  Serial.print("   |   ");

  Serial.print("E1: ");
  Serial.print(w1 - rpmM1);
  Serial.print("\tE2: ");
  Serial.print(w2 - rpmM2);
  Serial.print("\tE3: ");
  Serial.print(w3 - rpmM3);
  Serial.print("\tE4: ");
  Serial.println(w4 - rpmM4);
}


int rpmToPWM(float rpm)
{
  rpm = constrain(rpm, -MAX_RPM, MAX_RPM);
  int pwm = abs(rpm) * MAX_PWM / MAX_RPM;
  return pwm;
}

void readEncoder()
{
  unsigned long currentTime = millis();

  if (currentTime - lastEncoderTime >= INTERVAL)
  {
    // Current positions
    long posM1 = encM1.read();
    long posM2 = encM2.read();
    long posM3 = encM3.read();
    long posM4 = encM4.read();

    unsigned long deltaTime = currentTime - lastEncoderTime;

    // Tick differences
    long d1 = posM1 - lastPosM1;
    long d2 = posM2 - lastPosM2;
    long d3 = posM3 - lastPosM3;
    long d4 = posM4 - lastPosM4;

    // RPM calculation
    rpmM1 = ((float)d1 / TICKS_PER_REV) * (60000.0 / deltaTime) * -1;
    rpmM2 = ((float)d2 / TICKS_PER_REV) * (60000.0 / deltaTime) * -1;
    rpmM3 = ((float)d3 / TICKS_PER_REV) * (60000.0 / deltaTime) * -1;
    rpmM4 = ((float)d4 / TICKS_PER_REV) * (60000.0 / deltaTime) * -1;

    // Update last positions
    lastPosM1 = posM1;
    lastPosM2 = posM2;
    lastPosM3 = posM3;
    lastPosM4 = posM4;

    lastEncoderTime = currentTime;
  }
}

void driveMotor(uint8_t chA, uint8_t chB, float rpm)
{
  int pwm = rpmToPWM(rpm);

  if (rpm > 0)
  {
    pca40.setPWM(chA, 0, pwm);
    pca40.setPWM(chB, 0, 0);
  }
  else if (rpm < 0)
  {
    pca40.setPWM(chA, 0, 0);
    pca40.setPWM(chB, 0, pwm);
  }
  else
  {
    pca40.setPWM(chA, 0, 0);
    pca40.setPWM(chB, 0, 0);
  }
}

void pidCalculation()
{
  float dt = INTERVAL / 1000.0;

  // Motor 1
  err1 = w1 - rpmM1;
  integral1 += err1 * dt;
  float derivative1 = (err1 - prevErr1) / dt;
  pwm1 += Kp*err1 + Ki*integral1 + Kd*derivative1;
  prevErr1 = err1;

  // Motor 2
  err2 = w2 - rpmM2;
  integral2 += err2 * dt;
  float derivative2 = (err2 - prevErr2) / dt;
  pwm2 += Kp*err2 + Ki*integral2 + Kd*derivative2;
  prevErr2 = err2;

  // Motor 3
  err3 = w3 - rpmM3;
  integral3 += err3 * dt;
  float derivative3 = (err3 - prevErr3) / dt;
  pwm3 += Kp*err3 + Ki*integral3 + Kd*derivative3;
  prevErr3 = err3;

  // Motor 4
  err4 = w4 - rpmM4;
  integral4 += err4 * dt;
  float derivative4 = (err4 - prevErr4) / dt;
  pwm4 += Kp*err4 + Ki*integral4 + Kd*derivative4;
  prevErr4 = err4;

  pwm1 = constrain(pwm1, -MAX_RPM, MAX_RPM);
  pwm2 = constrain(pwm2, -MAX_RPM, MAX_RPM);
  pwm3 = constrain(pwm3, -MAX_RPM, MAX_RPM);
  pwm4 = constrain(pwm4, -MAX_RPM, MAX_RPM);
}

void outputMotors()
{
  driveMotor(M1A, M1B, pwm1);
  driveMotor(M2A, M2B, pwm2);
  driveMotor(M4A, M4B, pwm3);
  driveMotor(M3A, M3B, pwm4);
  digitalWrite(frontPneumatic, frontPneumaticState);
  digitalWrite(backPneumatic, backPneumaticState);
}

// void readInput() // auto 
// {
//   unsigned long now = millis();

//   switch (sequenceStep)
//   {
//     case 0: // initial state
//       Vx = 0;
//       Vy = 0;
//       digitalWrite(frontPneumatic, 0);
//       digitalWrite(backPneumatic, 0);
//       sequenceTimer = now;
//       sequenceStep = 1;
//       break;

//     case 1: // Vy = 10 for 0.5s
//       Vy = 10;
//       if (now - sequenceTimer >= 500)
//       {
//         Vy = 0;
//         sequenceTimer = now;
//         sequenceStep = 2;
//       }
//       break;

//     case 2: // pneumatic = 1 wait 0.2s
//       digitalWrite(frontPneumatic, 1);
//       digitalWrite(backPneumatic, 1);
//       if (now - sequenceTimer >= 200)
//       {
//         sequenceTimer = now;
//         sequenceStep = 3;
//       }
//       break;

//     case 3: // Vy = 10 for 0.2s
//       Vy = 10;
//       if (now - sequenceTimer >= 200)
//       {
//         Vy = 0;
//         sequenceTimer = now;
//         sequenceStep = 4;
//       }
//       break;

//     case 4: // front pneumatic OFF
//       digitalWrite(frontPneumatic, 0);
//       sequenceTimer = now;
//       sequenceStep = 5;
//       break;

//     case 5: // Vy = 10 for 0.5s
//       Vy = 10;
//       if (now - sequenceTimer >= 500)
//       {
//         Vy = 0;
//         sequenceTimer = now;
//         sequenceStep = 6;
//       }
//       break;

//     case 6: // back pneumatic OFF
//       digitalWrite(backPneumatic, 0);
//       sequenceTimer = now;
//       sequenceStep = 7;
//       break;

//     case 7: // Vy = 10 for 2s
//       Vy = 10;
//       if (now - sequenceTimer >= 2000)
//       {
//         Vy = 0;
//         sequenceStep = 8; // finished
//       }
//       break;
//   }
// }

void readInput() // manual
{
  if (Serial.available())
  {
    frontPneumaticState = Serial.parseInt();
    backPneumaticState  = Serial.parseInt();
    Vy = Serial.parseFloat();
    Vx = Serial.parseFloat();
    Wz = Serial.parseFloat();
    buffer = Serial.parseInt();
  }
}
