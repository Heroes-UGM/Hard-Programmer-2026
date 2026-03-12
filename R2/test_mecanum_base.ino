#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <Encoder.h>

/* =========================================================
   ================= MOTOR (PCA9685) =======================
   ========================================================= */
Adafruit_PWMServoDriver pca40 = Adafruit_PWMServoDriver(0x40);
Adafruit_PWMServoDriver pca60 = Adafruit_PWMServoDriver(0x60);

// Front Left
#define M1A 6
#define M1B 7

// Rear left front right
#define M2A 8
#define M2B 5

// Rear right
#define M4A 4
#define M4B 9

// Front Right rear left
#define M3A 12
#define M3B 13

Encoder encM1(10, 11); 
Encoder encM2(9, 8);   
Encoder encM3(7, 6);   
Encoder encM4(4, 5);   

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
float Vy = -10; // Percent -100% until +100% based on maximum rpm
float Wz = 0; // Percent -100% until +100% based on maximum rpm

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

void setup()
{
  Serial.begin(115200);

  Wire.begin();
  Wire.setClock(400000);

  pca40.begin();
  pca60.begin();

  pca40.setPWMFreq(1600);
  pca60.setPWMFreq(1600);

  Serial.setTimeout(50);
  
  Serial.println("Enter Vx Vy Wz (-100 to 100)");
}

void loop()
{
  readEncoder();
  readInput();
  mecanumControl();
  outputMotors();
  printData();
  delay(20);
}

void inverseKinematics(float Vx, float Vy, float Wz)
{
  float A = L + W;

  // +Vy = forward
  // +Vx = right
  // +Wz = clockwise

  w1 = (Vy + Vx + A*Wz);
  w2 = (Vy - Vx - A*Wz);
  w3 = (Vy - Vx + A*Wz);
  w4 = (Vy + Vx - A*Wz);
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

void readInput()
{
  //from controller
}

void printData()
{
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
  Serial.println(rpmM4);
}

int rpmToPWM(float rpm)
{
  rpm = constrain(rpm, -MAX_RPM, MAX_RPM);

  int pwm = abs(rpm) * MAX_PWM / MAX_RPM;

  return pwm;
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

void outputMotors()
{
  driveMotor(M1A, M1B, w1); // Front Left
  driveMotor(M2A, M2B, w2); // Front Right
  driveMotor(M3A, M3B, w3); // Rear Left
  driveMotor(M4A, M4B, w4); // Rear Right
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
