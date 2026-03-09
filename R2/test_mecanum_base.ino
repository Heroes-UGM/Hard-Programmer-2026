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
#define M1A 12
#define M1B 13

// Front Right
#define M2A 11
#define M2B 14

// Rear Left
#define M3A 10
#define M3B 15

// Rear Right
#define M4A 7
#define M4B 6

// Robot geometry 
float L = 0.21; // meter
float W = 0.29; // meter
float R = 0.05; // meter

// Robot velocity input (-500 to 500)
float Vx = 0; // Percent -100% until +100% based on maximum rpm
float Vy = 10; // Percent -100% until +100% based on maximum rpm
float Wz = 0; // Percent -100% until +100% based on maximum rpm

// Wheel speeds (RPM target)
float w1, w2, w3, w4;

const float MAX_RPM = 500;

const int MAX_PWM = 4095;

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
  Serial.println(w4);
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