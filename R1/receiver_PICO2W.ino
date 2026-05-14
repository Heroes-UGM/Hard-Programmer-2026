#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>

RF24 radio(8, 9); // CE, CSN

const byte address[6] = {'H','E','R','0','E','S'};

struct WheelData {
  float w1;
  float w2;
  float w3;
  float w4;
};

WheelData data;

float w1 = 0, w2 = 0, w3 = 0, w4 = 0;

unsigned long lastReceiveTime = 0;
const unsigned long timeout = 200;

unsigned long lastBuzzTime = 0;
const unsigned long buzzInterval = 200;
bool buzzState = false;

// M1
#define M1_CW   28
#define M1_CCW  20

// M2
#define M2_CW   27
#define M2_CCW  21

// M4
#define M4_CW   26
#define M4_CCW  22

// M3
#define M3_CW   17
#define M3_CCW  16

const int PWM_MAX = 255;  

void setup() {
  Serial.begin(115200);
  delay(1000);

  pinMode(M1_CW, OUTPUT); pinMode(M1_CCW, OUTPUT);
  pinMode(M2_CW, OUTPUT); pinMode(M2_CCW, OUTPUT);
  pinMode(M3_CW, OUTPUT); pinMode(M3_CCW, OUTPUT);
  pinMode(M4_CW, OUTPUT); pinMode(M4_CCW, OUTPUT);

  SPI1.setSCK(10);
  SPI1.setTX(11);
  SPI1.setRX(12);
  SPI1.begin();

  radio.begin(&SPI1);
  radio.setChannel(123);
  radio.setPALevel(RF24_PA_MAX);
  radio.openReadingPipe(0, address);
  radio.enableDynamicPayloads();
  radio.setDataRate(RF24_250KBPS);
  radio.startListening();
}

void loop() {
  getData();
  motorControl();
  printData();
}

void motorWrite(float w, int pinCW, int pinCCW) {

  int pwm = constrain(abs(w), 0, 255);

  if (w > 4) {

    analogWrite(pinCW, pwm);
    analogWrite(pinCCW, 0);

  } 
  else if (w < -4) {

    analogWrite(pinCW, 0);
    analogWrite(pinCCW, pwm);

  } 
  else {

    // STOP MOTOR
    analogWrite(pinCW, 0);
    analogWrite(pinCCW, 0);
  }
}

void motorControl() {
  motorWrite(w1, M1_CW, M1_CCW);
  motorWrite(w2, M2_CW, M2_CCW);
  motorWrite(w3, M3_CW, M3_CCW);
  motorWrite(w4, M4_CW, M4_CCW);
}

void printData() {
  Serial.print("W1: "); Serial.print(w1);
  Serial.print("  W2: "); Serial.print(w2);
  Serial.print("  W3: "); Serial.print(w3);
  Serial.print("  W4: "); Serial.println(w4);
}

void getData() {
  if (radio.available()) {
    radio.read(&data, sizeof(data));

    w1 = (data.w1 * 255.0) / 500.0;
    w2 = (data.w2 * 255.0) / 500.0;
    w3 = (data.w3 * 255.0) / 500.0;
    w4 = (data.w4 * 255.0) / 500.0;

    lastReceiveTime = millis();
  }

  if (millis() - lastReceiveTime > timeout) { // avoid zeroing 
    w1 = w2 = w3 = w4 = 0;
    unsigned long now = millis(); // Non-blocking flip-flop buzzer
    if (now - lastBuzzTime >= buzzInterval) {
      buzzState = !buzzState;
      lastBuzzTime = now;
    }
    if (buzzState) {
      analogWrite(13, 5);
    } else {
      analogWrite(13, 0);
    }
  }
}