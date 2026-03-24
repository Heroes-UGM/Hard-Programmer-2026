#include <SPI.h>
#include <RF24.h>

RF24 radio(8, 9); // CE, CSN
const byte address[6] = {'H','E','R','O','E','5'};

void setup() {
  Serial.begin(115200);
  delay(1000);

  // Custom SPI1 pins (if your board supports it)
  SPI1.setSCK(10);
  SPI1.setTX(11); // MOSI
  SPI1.setRX(12); // MISO
  SPI1.begin();

  if (!radio.begin(&SPI1)) {
    Serial.println("❌ nRF24 tidak terdeteksi!");
    while (1);
  } else {
    Serial.println("✅ nRF24 terdeteksi!");
  }
  radio.setChannel(90); // example channel

  radio.setPALevel(RF24_PA_LOW);
  radio.openReadingPipe(0, address);
  radio.setDataRate(RF24_2MBPS);
  radio.startListening(); // enter receive mode
  radio.printDetails();
}

struct MotorData {
  float w1, w2, w3, w4;
} data;

void loop() {
  if (radio.available()) {
    radio.read(&data, sizeof(data));
    Serial.print("W1: "); Serial.print(data.w1);
    Serial.print("  W2: "); Serial.print(data.w2);
    Serial.print("  W3: "); Serial.print(data.w3);
    Serial.print("  W4: "); Serial.println(data.w4);
  }
}