#include <SPI.h>
#include <RF24.h>

RF24 radio(9, 10);                // CE, CSN
const byte address[6] = {'H','E','R','O','E','5'};

// Example data to send
float w1 = 10.0;
float w2 = 20.0;
float w3 = 30.0;
float w4 = 40.0;

void setup() {
  Serial.begin(115200);
  delay(1000);

  if (!radio.begin()) {
    Serial.println("❌ nRF24 tidak terdeteksi!");
    while (1)
      ;
  } else {
    Serial.println("✅ nRF24 terdeteksi!");
  }
  
  radio.setChannel(90);            // example channel aman
  radio.setPALevel(RF24_PA_LOW);   // power level
  radio.openWritingPipe(address);  // set the receiver address
  radio.setDataRate(RF24_2MBPS);
  radio.stopListening();  // transmitter mode
}

void loop() {
  // send data as a struct
  struct WheelData {
    float w1, w2, w3, w4;
  } data;

  data.w1 = w1;
  data.w2 = w2;
  data.w3 = w3;
  data.w4 = w4;

  if (radio.write(&data, sizeof(data))) {
    Serial.print("Sent: ");
    Serial.print(data.w1);
    Serial.print(", ");
    Serial.print(data.w2);
    Serial.print(", ");
    Serial.print(data.w3);
    Serial.print(", ");
    Serial.println(data.w4);
  } else {
    Serial.println("❌ Send failed!");
  }

  // simulate changing data
  w1 += 1;
  w2 += 2;
  w3 += 3;
  w4 += 4;
  // delay(500); // send every 500 ms
}