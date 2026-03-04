#include <Encoder.h>

/*UART RX/TX diganti dari 1 dan 3 ke 16 17
Pin yang digunakan untuk encoder terpakai dua, Harus ada yang diganti */

// ================= UART =================
#define RXD2 16
#define TXD2 17

// ================= ENCODER PINS =================
const int EncA[10] = {22,19,5,16,34,36,13,27,33,26};
const int EncB[10] = {21,18,17,4,35,39,23,14,32,25};


// ================= ENCODER OBJECTS =================
Encoder encoders[10] = {
  Encoder(EncA[0], EncB[0]),
  Encoder(EncA[1], EncB[1]),
  Encoder(EncA[2], EncB[2]),
  Encoder(EncA[3], EncB[3]),
  Encoder(EncA[4], EncB[4]),
  Encoder(EncA[5], EncB[5]),
  Encoder(EncA[6], EncB[6]),
  Encoder(EncA[7], EncB[7]),
  Encoder(EncA[8], EncB[8]),
  Encoder(EncA[9], EncB[9])
};


// ================= RPM CONSTANTS =================
const float MOTOR_PPR  = 7.0;
const float GEAR_RATIO = 19.2;
const float TICKS_PER_REV = (MOTOR_PPR * 4.0) * GEAR_RATIO;


// ================= VARIABLES =================
long lastPos[10] = {0};
float rpm[10] = {0};

unsigned long lastTime = 0;
const int interval = 100;   // ms


// ================= SETUP =================
void setup() {

  Serial.begin(115200);
  Serial2.begin(115200, SERIAL_8N1, RXD2, TXD2);

  // for(int i = 0; i < 2; i++) {
  //   pinMode(EncA[i], INPUT_PULLUP);
  //   pinMode(EncB[i], INPUT_PULLUP);
  // }

  Serial.println("ESP32 Encoder Ready");
}


// ================= LOOP =================
void loop() {

  // ===== RPM Calculation =====
  if (millis() - lastTime >= interval) {

    for(int i = 0; i < 10; i++) {

      long newPos = encoders[i].read();
      long delta = newPos - lastPos[i];
      lastPos[i] = newPos;

      float rev = (float)delta / TICKS_PER_REV;
      float rps = rev / (interval / 1000.0);
      rpm[i] = rps * 60.0;
    


    // ===== Print RPM =====
  Serial.print(i);
  Serial.print(": ");
  Serial.print(rpm[i]);
  Serial.print(", ");
    }
    Serial.println();
    // ===== Send to Pico =====
Serial2.print("RPM ");

for (int i = 0; i < 10; i++) {
  Serial2.print(rpm[i]);
  if (i < 9) Serial2.print(",");
}
  Serial2.println();
    lastTime = millis();
    
  }
}