#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>

RF24 radio(8, 9); // CE, CSN

const byte address[6] = {'H','E','R','0','E','S'};
struct WheelData {float w1; float w2; float w3; float w4;};
WheelData data;
float w1 = 0, w2 = 0, w3 = 0, w4 = 0;
unsigned long lastReceiveTime = 0;   
const unsigned long timeout = 200;   

unsigned long lastBuzzTime = 0; // Diconnected Buzzer indicator
const unsigned long buzzInterval = 200; 
bool buzzState = false;

void setup() {
  Serial.begin(115200);
  delay(1000); // Wait PICO to configure serial communication

  SPI1.setSCK(10);
  SPI1.setTX(11); // MOSI
  SPI1.setRX(12); // MISO
  SPI1.begin();

  radio.begin(&SPI1);
  radio.setChannel(123); 
  radio.setPALevel(RF24_PA_MAX);
  radio.openReadingPipe(0, address);
  radio.enableDynamicPayloads();
  radio.setDataRate(RF24_250KBPS);
  radio.startListening();    
}

void loop()
{
  getData();
  printData();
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
    w1 = data.w1;
    w2 = data.w2;
    w3 = data.w3;
    w4 = data.w4;
    lastReceiveTime = millis();
    analogWrite(13, 0);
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
