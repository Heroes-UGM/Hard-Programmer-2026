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
#define BUZZER_PIN 22
#define LED_PIN 25
RF24 radio(CE_PIN, CSN_PIN);
const byte address[6] = {'H','E','R','0','E','S'};

struct __attribute__((packed)) WheelData {
  float w1;         // 4 bytes
  float w2;         // 4 bytes
  float w3;         // 4 bytes
  float w4;         // 4 bytes
  float w5;         // 4 bytes
  float w6;         // 4 bytes
  int16_t pwm7;       // 2 bytes 
  int16_t pwm9;       // 2 bytes 
  int16_t auxCommand; // 2 bytes 
  // Total Payload Size: 30 bytes (Safely under 32-byte max)
};
WheelData dataToSend;

//===================================
float maxRpm = 250.0; 
bool pidToggleState = true;        // true = 99, false = 98 (Starts at 99)
bool customMovementActive = false; // Tracks L3 button mode (Rotation)
int crossCycleState = 0;           // 3-Way Cycle Tracker: 0, 1, or 2
bool squareToggleState = false;    // false = 2, true = 3 (Starts at 2)
bool flashToggleState = false;     // false = 80, true = 81 (starts at 80)
unsigned long buzzerEndTime= 0;

volatile int raw_lx = 0;
volatile int raw_ly = 0;
volatile int raw_rx = 0;

void removePairedDevices();
void triggerBuzzer(int durationMs);
void updateBuzzer();
void notify();
void onConnect();
void onDisConnect();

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

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  removePairedDevices();

  // Set the structural initial state value
  dataToSend.auxCommand = 99; 
  dataToSend.w6 = 0.0; 
  dataToSend.pwm7 = 0.0;
  dataToSend.pwm9 = 0.0;

  PS4.attach(notify);
  PS4.attachOnConnect(onConnect);
  PS4.attachOnDisconnect(onDisConnect);
  
  Serial.println("Waiting for PS4 Controller Connection...");
  PS4.begin("60:ff:9e:e5:a6:df"); 
}

void loop() {
  static unsigned long lastTxTime = 0;

  static bool lastDownState = false;
  static bool lastUpState = false;
  static bool dpadUpToggle = false;    // Tracks the 15/16 alternate toggle state
  static bool lastR3State = false; 
  static bool lastL3State = false; 
  static bool lastCrossState = false; 
  static bool lastSquareState = false; 
  static bool lastStartState = false;

  if (millis() - lastTxTime >= 10) {
    lastTxTime = millis();

    if (PS4.isConnected()) {
      // ===================================
      // FLASH GREEN 
      // ===================================
      bool currentStartState = PS4.Options();
      if (currentStartState && !lastStartState) {
        flashToggleState = !flashToggleState; 
        dataToSend.auxCommand = flashToggleState ? 81 : 80;
        Serial.printf(">> FLASH COMMAND CHANGE: %d <<\n", dataToSend.auxCommand);
        triggerBuzzer(100);
      }
      lastStartState = currentStartState;

      // ===================================
      // D-PAD CONFIGURATION
      // ===================================
      bool currentUpState = PS4.Up();
      bool currentDownState = PS4.Down();

      dataToSend.w6 = 0.0; // Locked to 0

      // --- D-PAD UP (TOGGLE 15 / 16) ---
      if (currentUpState && !lastUpState) {
        dpadUpToggle = !dpadUpToggle;
        dataToSend.auxCommand = dpadUpToggle ? 15 : 16; 
        Serial.printf(">> D-PAD UP TOGGLED: AuxCmd %d <<\n", dataToSend.auxCommand);
        triggerBuzzer(100);
      }
      lastUpState = currentUpState;

      // --- D-PAD LEFT & RIGHT (PWM7 CONTROL) ---
      if (PS4.Right()) {
        dataToSend.pwm7 = 10.0;
      } else if (PS4.Left()) {
        dataToSend.pwm7 = -10.0;
      } else {
        dataToSend.pwm7 = 0.0;
      }

      // --- D-PAD DOWN ---
      if (currentDownState && !lastDownState) {
        if (maxRpm == 250.0) {
          maxRpm = 200.0;
          triggerBuzzer(250);
        } else if (maxRpm == 200.0) {
          maxRpm = 150.0;
          triggerBuzzer(100);
        } else {
          maxRpm = 250.0; 
          triggerBuzzer(500);
        }
        Serial.printf(">> MAX RPM CHANGED: %5.1f <<\n", maxRpm);
      }
      lastDownState = currentDownState;
  
      // ===================================
      // R3 BUTTON TOGGLE LOGIC (PID)
      // ===================================
      bool currentR3State = PS4.R3();
      if (currentR3State && !lastR3State) {
        pidToggleState = !pidToggleState; 
        dataToSend.auxCommand = pidToggleState ? 99 : 98;
        Serial.printf(">> PID COMMAND CHANGE: %d <<\n", dataToSend.auxCommand);
        triggerBuzzer(100);
      }
      lastR3State = currentR3State;

      // ===================================
      // L3 BUTTON TOGGLE LOGIC (MOVEMENT ROTATION ONLY)
      // ===================================
      bool currentL3State = PS4.L3();
      if (currentL3State && !lastL3State) {
        customMovementActive = !customMovementActive; 
        Serial.printf(">> MOVEMENT ORIENTATION: %s <<\n", customMovementActive ? "ROTATED (90° CCW)" : "NORMAL");
        triggerBuzzer(100);
        if (customMovementActive) digitalWrite(LED_PIN, HIGH);
        else digitalWrite(LED_PIN, LOW);
      }
      lastL3State = currentL3State;

      // ===================================
      // CROSS (X) BUTTON 3-WAY CYCLE LOGIC
      // ===================================
      bool currentCrossState = PS4.Cross();
      if (currentCrossState && !lastCrossState) {
        crossCycleState++;
        if (crossCycleState > 2) {
          crossCycleState = 0; 
        }

        if (crossCycleState == 0) {
          dataToSend.auxCommand = 11; 
        } else if (crossCycleState == 1) {
          dataToSend.auxCommand = 12; 
        } else if (crossCycleState == 2) {
          dataToSend.auxCommand = 13; 
        }

        Serial.printf(">> SERVO CYCLE CHANGED TO STATE %d: AuxCmd %d <<\n", crossCycleState, dataToSend.auxCommand);
        triggerBuzzer(100);
      }
      lastCrossState = currentCrossState;

      // ===================================
      // SQUARE BUTTON TOGGLE LOGIC
      // ===================================
      bool currentSquareState = PS4.Square();
      if (currentSquareState && !lastSquareState) {
        squareToggleState = !squareToggleState;
        dataToSend.auxCommand = squareToggleState ? 3 : 2;
        Serial.printf(">> SQUARE COMMAND CHANGE: %d <<\n", dataToSend.auxCommand);
        triggerBuzzer(100);
      }
      lastSquareState = currentSquareState;

      // ===================================
      // L1 / L2 TRIGGER CONTROL (PWM9)
      // ===================================
      if (PS4.L1()) {
        dataToSend.pwm9 = 10.0;
      } else if (PS4.L2()) {
        dataToSend.pwm9 = -10.0;
      } else {
        dataToSend.pwm9 = 0.0;
      }

      // ===================================
      // MOTOR 5 (R1 / R2) LOGIC
      // ===================================
      if (PS4.R1()) {
        dataToSend.w5 = 350.0;  
      } else if (PS4.R2()) {
        dataToSend.w5 = -350.0; 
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
        vx_raw = clean_ly / 128.0;
        vy_raw = -clean_lx / 128.0;
      } 
      else {
        vx_raw = -clean_lx / 128.0; 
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

      const float geom_factor = 0.78; 

      // O-MODE KINEMATICS
      float target_w1 = vy - vx + (wz * geom_factor); // Front Left
      float target_w2 = vy + vx - (wz * geom_factor); // Front Right
      float target_w3 = vy - vx - (wz * geom_factor); // Rear Left
      float target_w4 = vy + vx + (wz * geom_factor); // Rear Right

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
        Serial.printf("W1: %6.1f W2: %6.1f W3: %6.1f W4: %6.1f | PWM7: %2.1f | PWM9: %2.1f | AuxCmd: %d | MaxRPM: %5.1f\n",
                      dataToSend.w1, dataToSend.w2, dataToSend.w3, dataToSend.w4,
                      dataToSend.pwm7, dataToSend.pwm9, dataToSend.auxCommand, maxRpm);
      } 
    } 
    else {
      // Disconnected Failsafe State
      dataToSend.w1 = 0;
      dataToSend.w2 = 0;
      dataToSend.w3 = 0;
      dataToSend.w4 = 0;
      dataToSend.w5 = 0; 
      dataToSend.w6 = 0; 
      dataToSend.pwm7 = 0.0;
      dataToSend.pwm9 = 0.0;
      dataToSend.auxCommand = 10; 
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
  int count = esp_bt_gap_get_bond_device_num();
  if (count <= 0) {
    Serial.println("No paired Bluetooth devices found to clear.");
    return; 
  }
  
  Serial.printf("Clearing %d paired device(s) from memory...\n", count);
  
  // Safely allocate the exact size needed based on actual count
  uint8_t (*pairedDeviceBtAddr)[6] = (uint8_t(*)[6])malloc(count * 6);
  if (pairedDeviceBtAddr == NULL) return; // Memory allocation failed safeguard

  if (esp_bt_gap_get_bond_device_list(&count, pairedDeviceBtAddr) == ESP_OK) {
    for (int i = 0; i < count; i++) {
      esp_bt_gap_remove_bond_device(pairedDeviceBtAddr[i]);
    }
  }
  
  free(pairedDeviceBtAddr); // Clean up the allocated memory heap
  Serial.println("Pairing memory cleared successfully.");
}

void triggerBuzzer(int durationMs) {
  digitalWrite(BUZZER_PIN, HIGH);
  buzzerEndTime = millis() + durationMs;
}

void updateBuzzer() {
  if (millis() > buzzerEndTime) { digitalWrite(BUZZER_PIN, LOW); }
}
