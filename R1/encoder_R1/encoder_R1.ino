#define RXD2 16
#define TXD2 17

//==================================
// PNEUMATIC CONFIGURATION
//==================================
#define PNEUMATIC_PIN 15

//==================================
// ENCODER PINS — M1-M4 (tidak berubah)
//==================================
#define ENC1_A 33 
#define ENC1_B 32
#define ENC2_A 27 //mau diganti
#define ENC2_B 14
#define ENC3_A 21
#define ENC3_B 22
#define ENC4_A 13
#define ENC4_B 23

#define ENC5_A 19//PG28 staff
#define ENC5_B 18

#define ENC6_A 26 //Pg45 Lifting
#define ENC6_B 25
 
#define ENC7_A 5//PG45 box
#define ENC7_B 4

//==================================
// ENCODER COUNTERS
//==================================
volatile long count1 = 0;
volatile long count2 = 0;
volatile long count3 = 0;
volatile long count4 = 0;
volatile long count5 = 0;  // NEW: M7
volatile long count6 = 0;
volatile long count7 = 0; 
//==================================
// DATA STRUCT — diperluas dengan c5
//==================================
struct __attribute__((packed)) EncoderData {
  int32_t c1;
  int32_t c2;
  int32_t c3;
  int32_t c4;
  int32_t c5;  
  int32_t c6;
  int32_t c7;
};

//==================================
// ENCODER ISR — M1-M4 (tidak berubah)
//==================================
void IRAM_ATTR enc1ISR() {
  bool A = digitalRead(ENC1_A);
  bool B = digitalRead(ENC1_B);
  if (A == B) count1++; else count1--;
}

void IRAM_ATTR enc2ISR() {
  bool A = digitalRead(ENC2_A);
  bool B = digitalRead(ENC2_B);
  if (A == B) count2--; else count2++;
}

void IRAM_ATTR enc3ISR() {
  bool A = digitalRead(ENC3_A);
  bool B = digitalRead(ENC3_B);
  if (A == B) count3--; else count3++;
}

void IRAM_ATTR enc4ISR() {
  bool A = digitalRead(ENC4_A);
  bool B = digitalRead(ENC4_B);
  if (A == B) count4--; else count4++;
}

void IRAM_ATTR enc5ISR() {
  bool A = digitalRead(ENC5_A);
  bool B = digitalRead(ENC5_B);
  if (A == B) count5--; else count5++;
}
void IRAM_ATTR enc6ISR() {
  bool A = digitalRead(ENC6_A);
  bool B = digitalRead(ENC6_B);
  if (A == B) count6--; else count6++;
}
void IRAM_ATTR enc7ISR() {
  bool A = digitalRead(ENC7_A);
  bool B = digitalRead(ENC7_B);
  if (A == B) count7--; else count7++;
}

void setup() {
  Serial.begin(115200);
  Serial2.begin(115200, SERIAL_8N1, RXD2, TXD2);

  // Pneumatic
  pinMode(PNEUMATIC_PIN, OUTPUT);
  digitalWrite(PNEUMATIC_PIN, LOW);

  //==================================
  // PIN MODES — M1-M4 (tidak berubah)
  //==================================
  // 34/35/36/39: input-only, wajib pull-up eksternal
  pinMode(ENC1_A, INPUT_PULLUP);
  pinMode(ENC1_B, INPUT_PULLUP);
  pinMode(ENC2_A, INPUT_PULLUP);
  pinMode(ENC2_B, INPUT_PULLUP);
  pinMode(ENC3_A, INPUT_PULLUP);
  pinMode(ENC3_B, INPUT_PULLUP);
  pinMode(ENC4_A, INPUT_PULLUP);
  pinMode(ENC4_B, INPUT_PULLUP);
  pinMode(ENC5_A, INPUT_PULLUP);
  pinMode(ENC5_B, INPUT_PULLUP);
  pinMode(ENC6_A, INPUT_PULLUP);
  pinMode(ENC6_B, INPUT_PULLUP);
  pinMode(ENC7_A, INPUT_PULLUP);
  pinMode(ENC7_B, INPUT_PULLUP);


  //==================================
  // ATTACH INTERRUPTS — M1-M4 (tidak berubah)
  //==================================
  attachInterrupt(digitalPinToInterrupt(ENC1_A), enc1ISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC2_A), enc2ISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC3_A), enc3ISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC4_A), enc4ISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC5_A), enc5ISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC6_A), enc6ISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC7_A), enc7ISR, CHANGE);
  Serial.println("ESP32 Encoder Hub Ready — ENC1-ENC5 (M7 included)");
}

void loop() {
  // 1. TERIMA COMMAND DARI PICO (Pneumatic Control) — tidak berubah
  if (Serial2.available() >= 2) {
    if (Serial2.peek() == 0x55) {
      Serial2.read(); // buang header
      uint8_t incomingCmd = Serial2.read();
      Serial.printf("ESP32 RCVD CMD -> %d\n", incomingCmd);
      if (incomingCmd == 3) {
        digitalWrite(PNEUMATIC_PIN, HIGH);
      } else if (incomingCmd == 2) {
        digitalWrite(PNEUMATIC_PIN, LOW);
      }
    } else {
      Serial2.read(); // buang noise
    }
  }

  // 2. KIRIM DATA ENCODER KE PICO (Every 10ms) — diperluas dengan c5
  static unsigned long lastSend = 0;
  if (millis() - lastSend >= 20) {
    lastSend = millis();

    EncoderData encData;
    // Safe copy volatile data
    noInterrupts();
    encData.c1 = count1;
    encData.c2 = count2;
    encData.c3 = count3;
    encData.c4 = count4;
    encData.c5 = count5;
    encData.c6 = count6;
    encData.c7 = count7;
    interrupts();

    Serial.printf(
      "ESP32 SENDING -> C1:%ld | C2:%ld | C3:%ld | C4:%ld | C5:%ld | C6:%ld | C7:%ld\n",
      encData.c1, encData.c2, encData.c3, encData.c4, encData.c5, encData.c6, encData.c7
    );

    uint8_t header = 0xAA;
    Serial2.write(header);
    Serial2.write((byte*)&encData, sizeof(EncoderData));
  }
}
