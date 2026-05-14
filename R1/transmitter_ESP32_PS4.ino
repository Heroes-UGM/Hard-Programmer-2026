#include <PS4Controller.h>
#include <nRF24L01.h>
#include <RF24.h>
#include <BluetoothSerial.h> // Added to support SerialBT

BluetoothSerial SerialBT; // Instantiate the SerialBT object

RF24 radio(4, 5); // CE, CSN 


const byte address[6] = {'H','E','R','0','E','S'};

float Vx = 0.0;
float Vy = 0.0;
float Wz = 0.0;

float w1, w2, w3, w4; // Wheel speeds (RPM target)

struct WheelData
{
  float w1;
  float w2;
  float w3;
  float w4;
};
const float MAX_RPM = 497;

unsigned long lastBuzzTime = 0; // Diconnected Buzzer indicator
const unsigned long buzzInterval = 200; 
bool buzzState = false;

void setup() {
  Serial.begin(115200);
  pinMode(14, OUTPUT);
  radio.begin();
  radio.setChannel(123); 
  radio.setPALevel(RF24_PA_MAX);
  radio.openWritingPipe(address);
  radio.enableDynamicPayloads();
  radio.setDataRate(RF24_250KBPS);
  radio.stopListening(); // TX mode

  PS4.begin("22:22:22:22:22:22"); // Replace with your PS4 MAC address
  Serial.println("PS4 ready to connect!");
}

void loop() {
  if (PS4.isConnected()) {
    // Map left stick for Vx, Vy and right stick for w
    Vx = map(PS4.LStickX(), -128, 127, -255, 255);
    Vy = map(PS4.LStickY(), -128, 127, -255, 255);
    Wz = map(PS4.RStickX(), -128, 127, -180, 180);
    printData();
    omniControl();
    sendData(w1, w2, w3, w4);
  }
}

void inverseKinematics(float Vx, float Vy, float Wz)  // +Vy = forward || +Vx = right || +Wz = clockwise
{
  w3 = Vy + Vx + Wz;  // front left
  w2 = Vy - Vx - Wz;  // front right
  w4 = Vy + Vx - Wz;  // rear right
  w1 = Vy - Vx + Wz;  // rear left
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

void printData(){
    Serial.printf("Vx: %.2f   \tVy: %.2f   \tWz: %.2f    \t||\t  w1: %.2f\tw2: %.2f\tw3: %.2f\tw4: %.2f\t", Vx, Vy, Wz, w1, w2, w3, w4);
    Serial.printf("Battery: %d", PS4.Battery());
    if (PS4.Charging()) Serial.print(" (Charging)");
    Serial.println();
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
    // rgbLedWrite(RGB_BUILTIN, 0, 10, 0);  // Green RGB Connected
    analogWrite(14, 0);
  } else {
    printData();
    // rgbLedWrite(RGB_BUILTIN, 10, 0, 0); // Red RGB Disconnected    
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