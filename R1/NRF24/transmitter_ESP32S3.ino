#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>

RF24 radio(9, 10); // CE, CSN 

const byte address[6] = {'H','E','R','0','E','S'};

float Vx = 50; // Percent -100% until +100% based on maximum rpm
float Vy = 50; // Percent -100% until +100% based on maximum rpm
float Wz = 0; // Percent -100% until +100% based on maximum rpm

float w1, w2, w3, w4; // Wheel speeds (RPM target)

struct WheelData
{
  float w1;
  float w2;
  float w3;
  float w4;
};

const float MAX_RPM = 500;

unsigned long lastBuzzTime = 0; // Diconnected Buzzer indicator
const unsigned long buzzInterval = 200; 
bool buzzState = false;

void setup()
{
  Serial.begin(115200);
  pinMode(14, OUTPUT);
  radio.begin();
  radio.setChannel(123); 
  radio.setPALevel(RF24_PA_MAX);
  radio.openWritingPipe(address);
  radio.enableDynamicPayloads();
  radio.setDataRate(RF24_250KBPS);
  radio.stopListening(); // TX mode
}

void loop()
{
  readInput();
  omniControl();
  sendData(w1, w2, w3, w4);
}

void inverseKinematics(float Vx, float Vy, float Wz)  // +Vy = forward || +Vx = right || +Wz = clockwise
{
  w1 = Vy + Vx + Wz;  // front left
  w2 = Vy - Vx - Wz;  // front right
  w3 = Vy + Vx - Wz;  // rear right
  w4 = Vy - Vx + Wz;  // rear left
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

void omniControl()
{
  float vx = Vx / 100.0;
  float vy = Vy / 100.0;
  float wz = Wz / 100.0;

  inverseKinematics(vx, vy, wz);
  normalizeWheels();
  scaleToRPM();
}

void readInput() // from controller
{
  static unsigned long lastChange = 0;
  static int state = 0;

  static int vxValue = -100;
  static int vyValue = 0;
  static int wzValue = 0;

  unsigned long now = millis();
  if (now - lastChange >= 50) // update every 100 ms
  {
    lastChange = now;

    switch (state)
    {
      // Increment Vx from -100 to 100
      case 0:
        vxValue += 1;
        if (vxValue > 100) {
          vxValue = 100;
          state++;
        }
        Vx = vxValue; Vy = 0; Wz = 0;
        break;

      // Increment Vy from 0 to 100
      case 1:
        vyValue += 1;
        if (vyValue > 100) {
          vyValue = 100;
          state++;
        }
        Vx = 0; Vy = vyValue; Wz = 0;
        break;

      // Increment Wz from -100 to 100
      case 2:
        wzValue += 1;
        if (wzValue > 100) {
          wzValue = 100;
          state++;
        }
        Vx = 0; Vy = 0; Wz = wzValue;
        break;

      // Reset everything
      case 3:
        Vx = 0; Vy = 0; Wz = 0;
        vxValue = -100; vyValue = 0; wzValue = -100; // reset for next cycle
        state = 0; // restart
        break;
    }
  }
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

void sendData(float w1, float w2, float w3, float w4)
{
  WheelData data;

  data.w1 = w1;
  data.w2 = w2;
  data.w3 = w3;
  data.w4 = w4;

  if (radio.write(&data, sizeof(data))) {
    printData();
    rgbLedWrite(RGB_BUILTIN, 0, 10, 0);  // Green RGB Connected
    analogWrite(14, 0);
  } else {
    printData();
    rgbLedWrite(RGB_BUILTIN, 10, 0, 0); // Red RGB Disconnected    
    unsigned long now = millis(); // Non-blocking flip-flop buzzer
    if (now - lastBuzzTime >= buzzInterval) {
      buzzState = !buzzState;
      lastBuzzTime = now;
    }
    if (buzzState) {
      analogWrite(14, 10);
    } else {
      analogWrite(14, 0);
    }
  }
}
