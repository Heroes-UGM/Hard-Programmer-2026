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
// For ESP32 Hardware SPI (VSPI):
// MOSI -> Pin 23 | MISO -> Pin 19 | SCK -> Pin 18
#define CE_PIN   4  // Connect to NRF24 CE
#define CSN_PIN  5  // Connect to NRF24 CSN

RF24 radio(CE_PIN, CSN_PIN);
const byte address[6] = {'H','E','R','0','E','S'};

// Structure containing wheel targets (Matches receiver Pico side)
struct __attribute__((packed)) WheelData {
  float w1;
  float w2;
  float w3;
  float w4;
};
WheelData dataToSend;

//===================================
// PERFORMANCE SETTINGS
//===================================
const float MAX_RPM = 150.0; // Max target RPM for full joystick deflection

// Volatile variables updated safely via Bluetooth ISR interrupts
volatile int raw_lx = 0;
volatile int raw_ly = 0;
volatile int raw_rx = 0;

// Helper functions for setup
void removePairedDevices();
void printDeviceAddress();

void setup() {
  Serial.begin(115200);

  // 1. Initialize NRF24 Radio Configuration
  if (!radio.begin()) {
    Serial.println("NRF24 Hardware Error: Check wiring connections!");
  }
  radio.setChannel(123);
  radio.setPALevel(RF24_PA_MAX);
  radio.openWritingPipe(address);
  radio.enableDynamicPayloads();
  radio.setDataRate(RF24_250KBPS);
  radio.stopListening(); // Set explicitly to transmitter mode
  Serial.println("NRF24 Initialized Successfully.");

  // 2. Initialize PS4 Controller Bluetooth Interface
  PS4.attach(notify);
  PS4.attachOnConnect(onConnect);
  PS4.attachOnDisconnect(onDisConnect);
  
  // Note: If controller won't pair, insert your ESP32 MAC inside begin()
  PS4.begin("14:2b:2f:db:1a:f2"); 
  
  removePairedDevices();
  Serial.print("Transmitter System Bluetooth MAC: ");
  printDeviceAddress();
  Serial.println("\nWaiting for PS4 Controller Connection...");
}

void loop() {
  static unsigned long lastTxTime = 0;
  
  // Strictly enforce a 20ms transmission interval (50Hz) to feed the Pico's PID loops
  if (millis() - lastTxTime >= 20) {
    lastTxTime = millis();

    if (PS4.isConnected()) {
      
      // LAYER 1 DEADZONE: Suppress raw minor stick jitter near physical zero
      int clean_lx = (abs(raw_lx) < 15) ? 0 : raw_lx;
      int clean_ly = (abs(raw_ly) < 15) ? 0 : raw_ly;
      int clean_rx = (abs(raw_rx) < 15) ? 0 : raw_rx;

      // Convert raw stick byte ranges into unified coordinate vectors (-1.0 to 1.0)
      float vx = clean_lx / 128.0; // Lateral Strafe
      float vy = clean_ly / 128.0; // Longitudinal Forward/Reverse
      float wz = clean_rx / 128.0; // Rotational Angular Velocity

      // LAYER 2 DEADZONE: Force hard absolute zero on floating-point drift vectors
      if (abs(vx) < 0.04) vx = 0.0;
      if (abs(vy) < 0.04) vy = 0.0;
      if (abs(wz) < 0.04) wz = 0.0;

      //===========================================================
      // KINEMATICS MATRIX: MECANUM "O" CONFIGURATION
      // Mappings: w1=FL | w2=FR | w3=BR | w4=BL
      // Exact Geometry Factor: 0.40m (lx) + 0.42m (ly) = 0.82
      //===========================================================
      const float geom_factor = 0.82; 

      float target_w1 = vy - vx + (wz * geom_factor); // Front Left
      float target_w2 = vy + vx - (wz * geom_factor); // Front Right
      float target_w3 = vy - vx - (wz * geom_factor); // Back Right
      float target_w4 = vy + vx + (wz * geom_factor); // Back Left

      // Convert scaling vectors directly into output target RPM speeds
      dataToSend.w1 = constrain(target_w1, -1.0, 1.0) * MAX_RPM;
      dataToSend.w2 = constrain(target_w2, -1.0, 1.0) * MAX_RPM;
      dataToSend.w3 = constrain(target_w3, -1.0, 1.0) * MAX_RPM;
      dataToSend.w4 = constrain(target_w4, -1.0, 1.0) * MAX_RPM;

      // Blast data payload over the airwaves to the Pico
      bool tx_success = radio.write(&dataToSend, sizeof(WheelData));

      // Diagnostics Telemetry (Outputs matching your exact terminal debug logs)
      int mockBattery = 10; 
      Serial.printf("Vx: %4.2f    Vy: %4.2f    Wz: %4.2f    ||    w1: %5.2f    w2: %5.2f    w3: %5.2f    w4: %5.2f    Battery: %d %s\n",
                    vx, vy, wz, dataToSend.w1, dataToSend.w2, dataToSend.w3, dataToSend.w4, mockBattery, tx_success ? "SENT" : "FAIL");
    } 
    else {
      // Safety Fallback: System zero-halts wheels if connection to controller drops
      dataToSend.w1 = 0.0;
      dataToSend.w2 = 0.0;
      dataToSend.w3 = 0.0;
      dataToSend.w4 = 0.0;
      radio.write(&dataToSend, sizeof(WheelData));
    }
  }
}

// Interrupt service routine executing automatically on new controller packets
void notify() {
  raw_lx = PS4.LStickX();
  raw_ly = PS4.LStickY();
  raw_rx = PS4.RStickX();
}

void onConnect() {
  Serial.println("Status Link: PS4 Controller CONNECTED!");
}

void onDisConnect() {
  Serial.println("Status Link: PS4 Controller DISCONNECTED!");
}

void removePairedDevices() {
  uint8_t pairedDeviceBtAddr[20][6];
  int count = esp_bt_gap_get_bond_device_num();
  esp_bt_gap_get_bond_device_list(&count, pairedDeviceBtAddr);
  for (int i = 0; i < count; i++) {
    esp_bt_gap_remove_bond_device(pairedDeviceBtAddr[i]);
  }
}

void printDeviceAddress() {
  const uint8_t* point = esp_bt_dev_get_address();
  for (int i = 0; i < 6; i++) {
    char str[3];
    sprintf(str, "%02x", (int)point[i]);
    Serial.print(str);
    if (i < 5) Serial.print(":");
  }
}
