// Robot geometry 
float L = 0.21; // meter
float W = 0.29; // meter
float R = 0.05; // meter

// Robot velocity input (-500 to 500)
float Vx = 0; // Percent -100% until +100% based on maximum rpm
float Vy = 0; // Percent -100% until +100% based on maximum rpm
float Wz = 0; // Percent -100% until +100% based on maximum rpm

// Wheel speeds (RPM target)
float w1, w2, w3, w4;

const float MAX_RPM = 500;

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

void setup()
{
  Serial.begin(115200);
  Serial.setTimeout(50);

  Serial.println("Enter Vx Vy Wz (-500 to 500)");
  Serial.println("Example: 200 0 0");
}

void loop()
{
  readInput();

  mecanumControl();

  printData();

  // delay(200);
}
