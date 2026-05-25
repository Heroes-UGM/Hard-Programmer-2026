#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>
#include <PS4Controller.h>
#include "esp_bt_main.h"
#include "esp_bt_device.h"
#include "esp_gap_bt_api.h"
#include "esp_err.h"

//===================================
// NRF24 PIN CONFIGURATION
//===================================
#define CE_PIN   4  
#define CSN_PIN  5  
#define BUZZER_PIN 21
RF24 radio(CE_PIN, CSN_PIN);
const byte address[6] = {'H','E','R','0','E','S'};

struct __attribute__((packed)) WheelData {
  float w1;
  float w2;
  float w3;
  float w4;
  float w5; 
  int auxCommand; 
};
WheelData dataToSend;

//===================================
float maxRpm = 425.0; 
bool pidToggleState = false; 
bool customMovementActive = false; // Tracks Circle button mode (Rotation)
bool servoToggleState = false;     // Tracks Cross (X) button mode (Servo)

unsigned long buzzerEndTime= 0;

volatile int raw_lx = 0;
volatile int raw_ly = 0;
volatile int raw_rx = 0;

void removePairedDevices();

void setup() {
  Serial.begin(115200);

  if (!radio.begin()) {
    Serial.println("NRF24 Hardware Error: Check wiring connections!");
  }
  
  if (radio.isChipConnected()) {
    Serial.println("STATUS HARDWARE: TRANSMITTER NRF24 READY");
  } else {
    Serial.println("STATUS HARDWARE: TRANSMITTER NRF24 NOT FOUND! Check CE/CSN/SPI wires.");
  }
  
  radio.setChannel(123);
  radio.setPALevel(RF24_PA_HIGH); 
  radio.openWritingPipe(address);
  radio.enableDynamicPayloads();
  radio.setDataRate(RF24_250KBPS);
  radio.stopListening(); 
  Serial.println("NRF24 Initialized Successfully.");

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  removePairedDevices();

  PS4.attach(notify);
  PS4.attachOnConnect(onConnect);
  PS4.attachOnDisconnect(onDisConnect);
  
  Serial.println("Waiting for PS4 Controller Connection...");
  PS4.begin("60:ff:9e:e5:a6:df"); 
}

void loop() {
  static unsigned long lastTxTime = 0;

  static bool lastUpState = false;
  static bool lastDownState = false;
  static bool lastTriangleState = false; 
  static bool lastCircleState = false; 
  static bool lastCrossState = false; // Tracker for the X button

  if (millis() - lastTxTime >= 10) {
    lastTxTime = millis();

    if (PS4.isConnected()) {

      // ===================================
      // D-PAD MAX RPM CONFIGURATION
      // ===================================
      bool currentUpState = PS4.Up();
      bool currentDownState = PS4.Down();

      if (currentUpState && !lastUpState) {
        maxRpm += 25.0;
        if (maxRpm > 425.0) maxRpm = 425.0;
        triggerBuzzer(100);
      }
      
      if (currentDownState && !lastDownState) {
        maxRpm -= 25.0;
        if (maxRpm < 150.0) maxRpm = 150.0;
        triggerBuzzer(100);
      }

      lastUpState = currentUpState;
      lastDownState = currentDownState;

      // ===================================
      // TRIANGLE BUTTON TOGGLE LOGIC
      // ===================================
      bool currentTriangleState = PS4.Triangle();
      if (currentTriangleState && !lastTriangleState) {
        pidToggleState = !pidToggleState; 
        Serial.printf(">> PID TOGGLED LOCALLY: %s <<\n", pidToggleState ? "ON" : "OFF");
        triggerBuzzer(100);
      }
      lastTriangleState = currentTriangleState;

      // ===================================
      // CIRCLE BUTTON TOGGLE LOGIC (MOVEMENT ROTATION ONLY)
      // ===================================
      bool currentCircleState = PS4.Circle();
      if (currentCircleState && !lastCircleState) {
        customMovementActive = !customMovementActive; 
        Serial.printf(">> MOVEMENT ORIENTATION: %s <<\n", customMovementActive ? "ROTATED (90° CCW)" : "NORMAL");
        triggerBuzzer(100);
      }
      lastCircleState = currentCircleState;

      // ===================================
      // CROSS (X) BUTTON TOGGLE LOGIC (SERVO CONTROL)
      // ===================================
      bool currentCrossState = PS4.Cross();
      if (currentCrossState && !lastCrossState) {
        servoToggleState = !servoToggleState; 
        Serial.printf(">> SERVO COMMAND: %s <<\n", servoToggleState ? "MOVED (200°)" : "RESET (120°)");
        triggerBuzzer(100);
      }
      lastCrossState = currentCrossState;

      // Map the Cross toggle state to the auxCommand integer (1 = Servo move, 0 = Servo reset)
      dataToSend.auxCommand = servoToggleState ? 1 : 0;

      // ===================================
      // MOTOR 5 (R1 / R2) LOGIC
      // ===================================
      if (PS4.R1()) {
        dataToSend.w5 = 425.0;  
      } else if (PS4.R2()) {
        dataToSend.w5 = -425.0; 
      } else {
        dataToSend.w5 = 0.0;    
      }

      // ===================================
      // JOYSTICK DATA PROCESSING
      // ===================================
      int clean_lx = (abs(raw_lx) < 15) ? 0 : raw_lx;
      int clean_ly = (abs(raw_ly) < 15) ? 0 : raw_ly;
      int clean_rx = (abs(raw_rx) < 15) ? 0 : raw_rx;

      float vx_raw = 0.0;
      float vy_raw = 0.0;

      if (customMovementActive) {
        // Front Push (ly > 0) -> Strafe Left (vx_raw > 0)
        // Back Push  (ly < 0) -> Strafe Right (vx_raw < 0)
        vx_raw = clean_ly / 128.0;

        // Right Push (lx > 0) -> Front (vy_raw > 0)
        // Left Push  (lx < 0) -> Back (vy_raw < 0)
        vy_raw = clean_lx / 128.0;
      } 
      else {
        // Standard Configuration Mode
        vx_raw = -(clean_lx / 128.0); 
        vy_raw = clean_ly / 128.0;
      }

      float wz_raw = clean_rx / 128.0; 

      float vx = vx_raw * vx_raw * vx_raw;
      float vy = vy_raw * vy_raw * vy_raw;
      float wz = wz_raw * wz_raw * wz_raw;

      if (abs(vx) < 0.04) vx = 0.0;
      if (abs(vy) < 0.04) vy = 0.0;
      if (abs(wz) < 0.04) wz = 0.0;

      float magnitude = sqrt(vx*vx + vy*vy + wz*wz);
      float gain = 0.5f + 0.5f * magnitude;

      const float geom_factor = 0.82; 

      float target_w1 = vy - vx + (wz * geom_factor); 
      float target_w2 = vy + vx - (wz * geom_factor); 
      float target_w3 = vy - vx - (wz * geom_factor); 
      float target_w4 = vy + vx + (wz * geom_factor); 

      target_w1 *= gain;
      target_w2 *= gain;
      target_w3 *= gain;
      target_w4 *= gain;

      dataToSend.w1 = constrain(target_w1, -1.0, 1.0) * maxRpm;
      dataToSend.w2 = constrain(target_w2, -1.0, 1.0) * maxRpm;
      dataToSend.w3 = constrain(target_w3, -1.0, 1.0) * maxRpm;
      dataToSend.w4 = constrain(target_w4, -1.0, 1.0) * maxRpm;

      bool tx_success = radio.write(&dataToSend, sizeof(WheelData));

      static unsigned long lastLogTime = 0;
      if (millis() - lastLogTime >= 100) {
        lastLogTime = millis();
        Serial.printf("W1: %6.1f  W2: %6.1f  W3: %6.1f  W4: %6.1f | SrvCmd: %d | MODE: %s | MaxRPM: %5.1f\n",
                      dataToSend.w1, dataToSend.w2, dataToSend.w3, dataToSend.w4,
                      dataToSend.auxCommand, 
                      customMovementActive ? "ROTATED" : "NORMAL", maxRpm);
      }
    } 
    else {
      // Disconnected Failsafe State
      dataToSend.w1 = 0;
      dataToSend.w2 = 0;
      dataToSend.w3 = 0;
      dataToSend.w4 = 0;
      dataToSend.w5 = 0; 
      dataToSend.auxCommand = 0; // Failsafe returns servo to 120°
      radio.write(&dataToSend, sizeof(WheelData));
    }
  }
  updateBuzzer();
}

void notify() {
  raw_lx = PS4.LStickX();
  raw_ly = PS4.LStickY();
  raw_rx = PS4.RStickX();
}

void onConnect() {
  Serial.println("PS4 Controller Successfully Connected!");
}

void onDisConnect() {
  Serial.println("PS4 Controller Disconnected!");
}

void removePairedDevices() {
  uint8_t pairedDeviceBtAddr[20][6];
  int count = esp_bt_gap_get_bond_device_num();
  esp_bt_gap_get_bond_device_list(&count, pairedDeviceBtAddr);
  for (int i = 0; i < count; i++) {
    esp_bt_gap_remove_bond_device(pairedDeviceBtAddr[i]);
  }
}

void triggerBuzzer(int durationMs) {
  digitalWrite(BUZZER_PIN, HIGH);
  buzzerEndTime = millis() + durationMs;
}

void updateBuzzer() {
  if (millis() > buzzerEndTime) { digitalWrite(BUZZER_PIN, LOW); }
}
