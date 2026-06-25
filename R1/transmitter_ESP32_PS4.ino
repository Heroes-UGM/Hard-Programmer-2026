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
  float w1;           // 4 bytes
  float w2;           // 4 bytes
  float w3;           // 4 bytes
  float w4;           // 4 bytes
  int8_t pwm5;        // 1 bytes
  int8_t pwm6;        // 1 bytes
  int8_t pwm7;        // 1 bytes
  int8_t pwm8;        // 1 bytes 
  int8_t pwm9;        // 1 bytes
  int8_t servoCommand; // 1 bytes 
  int8_t auxCommand;  // 1 bytes 
  // Total Payload Size: 23 bytes (Safely under 32-byte max)
};
WheelData dataToSend;

//===================================
float maxRpm = 100.0;
bool pidToggleState       = true;   // true = 99, false = 98
bool customMovementActive = false;  // L3 rotation mode
int circleCycleState = 0;           // 3-Way Cycle Tracker: 0, 1, or 2
bool squareToggleState    = false;  // false = 2, true = 3
bool flashToggleState     = false;  // false = 80, true = 81
unsigned long buzzerEndTime = 0;

// Arena Mode
enum ArenaMode { ARENA_1 = 1, ARENA_2 = 2, ARENA_3 = 3 };
ArenaMode currentArena = ARENA_1;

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

  dataToSend.auxCommand = 99;
  dataToSend.pwm5   = 0;
  dataToSend.pwm6   = 0;
  dataToSend.pwm7 = 0;
  dataToSend.pwm8   = 0;
  dataToSend.pwm9 = 0;

  PS4.attach(notify);
  PS4.attachOnConnect(onConnect);
  PS4.attachOnDisconnect(onDisConnect);

  Serial.println("Waiting for PS4 Controller Connection...");
  PS4.begin("60:ff:9e:e5:a6:df");
}

void loop() {
  static unsigned long lastTxTime = 0;

  // Shared trackers
  // static bool lastSelectState   = false; // Share -> arena cycle
  static bool lastCrossState     = false;
  static bool lastR3State       = false;
  static bool lastL3State       = false;
  static bool lastSelectState   = false;
  static bool lastHomeState     = false;
  static bool lastOptionsState  = false;
  // Arena 1 trackers
  static bool lastSquareStateA1   = false;
  static bool lastTriangleStateA1 = false;
  static bool lastCircleStateA1    = false;

  // Arena 2 trackers
  // static bool lastLeftStateA2  = false;
  // static bool lastRightStateA2 = false;
  // static bool lastCrossStateA2 = false;

  // Arena 3 trackers
  // static bool lastLeftStateA3     = false;
  // static bool lastRightStateA3    = false;
  static bool lastTriangleStateA3 = false;

  if (millis() - lastTxTime >= 10) {
    lastTxTime = millis();

    if (PS4.isConnected()) {

      // ===================================
      // ARENA SWITCH — Share cycle 1→2→3→1
      // ===================================
      bool currentSelectState = PS4.Share();
      bool currentHomeState   = PS4.PSButton();
      bool currentOptionsState = PS4.Options();

      if (currentSelectState && !lastSelectState) {
        currentArena = ARENA_1; 
        triggerBuzzer(150);
        dataToSend.auxCommand = 80;
      } else if (currentHomeState && !lastHomeState) {
        currentArena = ARENA_2;
        triggerBuzzer(300);
        dataToSend.auxCommand = 80;
      } else if (currentOptionsState && !lastOptionsState) {
        currentArena = ARENA_3;
        triggerBuzzer(450);
        dataToSend.auxCommand = 80;
      }
      
      lastSelectState  = currentSelectState;
      lastHomeState    = currentHomeState;
      lastOptionsState = currentOptionsState;

      // if (currentSelectState && !lastSelectState) {
      //   if      (currentArena == ARENA_1) currentArena = ARENA_2;
      //   else if (currentArena == ARENA_2) currentArena = ARENA_3;
      //   else                              currentArena = ARENA_1;

      //   // Buzzer: 1 beep = Arena1, 2 beep = Arena2, 3 beep = Arena3
      //   if (currentArena == ARENA_1) {
      //     triggerBuzzer(300);
      //   } else if (currentArena == ARENA_2) {
      //     triggerBuzzer(100); delay(150); triggerBuzzer(100);
      //   } else {
      //     triggerBuzzer(100); delay(150); triggerBuzzer(100); delay(150); triggerBuzzer(100);
      //   }
      //   Serial.printf(">> ARENA %d <<\n", currentArena);
      // }
      // lastSelectState = currentSelectState;

      // ===================================
      // ALL CONTROL 
      // ===================================

      // D-Down: turunkan maxRpm
      bool currentCrossState = PS4.Cross();
      if (currentCrossState && !lastCrossState) {
        if (maxRpm == 250.0)      { maxRpm = 200.0; triggerBuzzer(350); }
        else if (maxRpm == 200.0) { maxRpm = 150.0; triggerBuzzer(200); }
        else if (maxRpm == 150.0) { maxRpm = 100.0; triggerBuzzer(100); }
        else if (maxRpm == 100.0) { maxRpm = 250.0; triggerBuzzer(500); }
        Serial.printf(">> MAX RPM: %.1f <<\n", maxRpm);
      }
      lastCrossState = currentCrossState;

      // R3: PID toggle
      bool currentR3State = PS4.R3();
      if (currentR3State && !lastR3State) {
        pidToggleState = !pidToggleState;
        dataToSend.auxCommand = pidToggleState ? 99 : 98;
        if(dataToSend.auxCommand == 99)
          triggerBuzzer(300);
        else if(dataToSend.auxCommand == 98)
          triggerBuzzer(150);
        Serial.printf(">> PID: %d <<\n", dataToSend.auxCommand);
      }
      lastR3State = currentR3State;

      // L3: rotasi movement
      bool currentL3State = PS4.L3();
      if (currentL3State && !lastL3State) {
        customMovementActive = !customMovementActive;
        digitalWrite(LED_PIN, customMovementActive ? HIGH : LOW);
        triggerBuzzer(100);
        Serial.printf(">> MOVEMENT: %s <<\n", customMovementActive ? "ROTATED" : "NORMAL");
      }
      lastL3State = currentL3State;

      // ===================================
      // Reset output per cycle
      // ===================================
      dataToSend.pwm5 = 0;
      dataToSend.pwm6 = 0;
      dataToSend.pwm7 = 0;
      dataToSend.pwm8 = 0;
      dataToSend.pwm9 = 0;

              // R1/R2: PG28 staff
      if      (PS4.R1()) dataToSend.pwm5 =  10;
      else if (PS4.R2()) dataToSend.pwm5 = -10;

      // ===================================
      // ARENA 1
      // L1/L2    : servo staff (auxCommand 16 17)
      // R1/R2    : PG28 staff (w5)
      // Square   : pneumatic toggle
      // Triangle : Green LED toggle
      // D-Down   : maxSpeed (shared)
      // ===================================
      if (currentArena == ARENA_1) {

        // L1/L2: servo staff
        if      (PS4.L1()) dataToSend.servoCommand = 19;
        else if (PS4.L2()) dataToSend.servoCommand = 18;
        else dataToSend.servoCommand = 10;

        // Square: pneumatic toggle
        bool currentSquareState = PS4.Square();
        if (currentSquareState && !lastSquareStateA1) {
          squareToggleState = !squareToggleState;
          dataToSend.auxCommand = squareToggleState ? 3 : 2;
          triggerBuzzer(100);
          Serial.printf(">> PNEUMATIC: %d <<\n", dataToSend.auxCommand);
        }
        lastSquareStateA1 = currentSquareState;

        // Triangle: Green LED toggle
        bool currentTriangleState = PS4.Triangle();
        if (currentTriangleState && !lastTriangleStateA1) {
          flashToggleState = !flashToggleState;
          dataToSend.auxCommand = flashToggleState ? 81 : 80;
          triggerBuzzer(100);
          Serial.printf(">> LED: %d <<\n", dataToSend.auxCommand);
        }
        lastTriangleStateA1 = currentTriangleState;
      
              // ===================================
      // CROSS (X) BUTTON 3-WAY CYCLE LOGIC
      // ===================================
      bool currentCircleState = PS4.Circle();
      if (currentCircleState && !lastCircleStateA1) {
        circleCycleState++;
        if (circleCycleState > 2) {
          circleCycleState = 0; 
        }

        if (circleCycleState == 0) {
          dataToSend.servoCommand = 11; 
        } else if (circleCycleState == 1) {
          dataToSend.servoCommand = 12; 
        } else if (circleCycleState == 2) {
          dataToSend.servoCommand = 13; 
        }

        Serial.printf(">> SERVO CYCLE CHANGED TO STATE %d: AuxCmd %d <<\n", circleCycleState, dataToSend.auxCommand);
        triggerBuzzer(100);
      }
      lastCircleStateA1 = currentCircleState;

      // ===================================
      // ARENA 2
      // L1/L2        : M7 arm (pwm7)
      // D-Left/Right : M9 arm (pwm9)
      // Cross        : M8 open/close (auxCMD 15/16)
      // D-Down       : maxSpeed (shared)
      // ===================================
      }else if (currentArena == ARENA_2) {

        // L1/L2: M7 arm
      if      (PS4.L1()) dataToSend.pwm7 =  10;
      else if (PS4.L2()) dataToSend.pwm7 = -10;
      else dataToSend.pwm7 = 0;
      // //-----D-Pad Toggle close open grab----
      // bool currentCrossState = PS4.Cross();
      // if (currentCrossState && !lastCrossStateA2) {
      //   currentCrossState = !currentCrossState;
      //   dataToSend.auxCommand = currentCrossState ? 15 : 16; 
      //   Serial.printf(">> D-PAD UP TOGGLED: AuxCmd %d <<\n", dataToSend.auxCommand);
      //   triggerBuzzer(100);
      // }
      // lastCrossStateA2 = currentCrossState;

        // --- D-PAD LEFT & RIGHT (PWM8 CONTROL) ---
        if (PS4.Right()) {
          dataToSend.pwm8 = 10.0;
        } else if (PS4.Left()) {
          dataToSend.pwm8 = -10.0;
        } else {
          dataToSend.pwm8 = 0.0;
        }

        // --- D-PAD UP & DOWN (PWM9 CONTROL) ---
        if (PS4.Up()) {
          dataToSend.pwm9 = 10.0;
        } else if (PS4.Down()) {
          dataToSend.pwm9 = -10.0;
        } else {
          dataToSend.pwm9 = 0.0;
        }
      }

      // ===================================
      // ARENA 3
      // L1/L2        : M7 arm (pwm7)
      // D-Left/Right : M8 arm (pwm9)
      // R1/R2        : PG28 staff (w5)
      // Square        : M9 open/close (hold)
      // Triangle     : LED toggle
      // Cross       : lift naik (w6)
      // Circle       : lift turun (w6)
      // D-Down       : maxSpeed (shared)
      // ===================================
      else {

        // L1/L2: M7 arm
        if      (PS4.L1()) dataToSend.pwm7 =  10;
        else if (PS4.L2()) dataToSend.pwm7 = -10;
        else dataToSend.pwm7 = 0;

        // --- D-PAD LEFT & RIGHT (PWM8 CONTROL) ---
        if (PS4.Right()) {
          dataToSend.pwm8 = 10.0;
        } else if (PS4.Left()) {
          dataToSend.pwm8 = -10.0;
        } else {
          dataToSend.pwm8 = 0.0;
        }

        // --- D-PAD UP & DOWN (PWM9 CONTROL) ---
        if (PS4.Up()) {
          dataToSend.pwm9 = 10.0;
        } else if (PS4.Down()) {
          dataToSend.pwm9 = -10.0;
        } else {
          dataToSend.pwm9 = 0.0;
        }

        //   // Cross: M8 toggle
        // bool currentCrossState = PS4.Cross();
        // if (currentCrossState && !lastCrossStateA2) {
        //   currentCrossState = !currentCrossState;
        //   dataToSend.auxCommand = currentCrossState ? 15 : 16; 
        //   Serial.printf(">> D-PAD UP TOGGLED: AuxCmd %d <<\n", dataToSend.auxCommand);
        //   triggerBuzzer(100);
        // }
        // lastCrossStateA2 = currentCrossState;

        // Triangle: LED toggle
        bool currentTriangleState = PS4.Triangle();
        if (currentTriangleState && !lastTriangleStateA3) {
          flashToggleState = !flashToggleState;
          dataToSend.auxCommand = flashToggleState ? 82 : 80;
          triggerBuzzer(100);
          Serial.printf(">> LED: %d <<\n", dataToSend.auxCommand);
        }
        lastTriangleStateA3 = currentTriangleState;

        // Square/Circle: lift naik/turun
        if      (PS4.Square()) dataToSend.pwm6 =  10;
        else if (PS4.Circle()) dataToSend.pwm6 = -10;
        else dataToSend.pwm6 = 0;
      }

      // ===================================
      // JOYSTICK 
      // ===================================
      int clean_lx = (abs(raw_lx) < 15) ? 0 : raw_lx;
      int clean_ly = (abs(raw_ly) < 15) ? 0 : raw_ly;
      int clean_rx = (abs(raw_rx) < 15) ? 0 : raw_rx;

      float vx_raw = customMovementActive ?  clean_ly / 128.0 : -clean_lx / 128.0;
      float vy_raw = customMovementActive ? -clean_lx / 128.0 :  clean_ly / 128.0;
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

      float target_w1 = (vy - vx + wz * geom_factor) * gain;
      float target_w2 = (vy + vx - wz * geom_factor) * gain;
      float target_w3 = (vy - vx - wz * geom_factor) * gain;
      float target_w4 = (vy + vx + wz * geom_factor) * gain;

      dataToSend.w1 = constrain(target_w1, -1.0, 1.0) * maxRpm;
      dataToSend.w2 = constrain(target_w2, -1.0, 1.0) * maxRpm;
      dataToSend.w3 = constrain(target_w3, -1.0, 1.0) * maxRpm;
      dataToSend.w4 = constrain(target_w4, -1.0, 1.0) * maxRpm;

      radio.write(&dataToSend, sizeof(WheelData));

      static unsigned long lastLogTime = 0;
      if (millis() - lastLogTime >= 100) {
        lastLogTime = millis();
        Serial.printf("ARENA:%d | W1:%6.1f W2:%6.1f W3:%6.1f W4:%6.1f | PWM7:%d PWM9:%d | AuxCmd:%d | MaxRPM:%.1f\n",
          currentArena,
          dataToSend.w1, dataToSend.w2, dataToSend.w3, dataToSend.w4,
          dataToSend.pwm7, dataToSend.pwm9, dataToSend.auxCommand, maxRpm);
      }

    } else {
      // Disconnected Failsafe
      dataToSend.w1 = 0; dataToSend.w2 = 0;
      dataToSend.w3 = 0; dataToSend.w4 = 0;
      dataToSend.pwm5 = 0; dataToSend.pwm6 = 0;
      dataToSend.pwm8 = 0;
      dataToSend.pwm7 = 0; dataToSend.pwm9 = 0;
      dataToSend.auxCommand = 10; dataToSend.servoCommand = 10;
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
  uint8_t (*pairedDeviceBtAddr)[6] = (uint8_t(*)[6])malloc(count * 6);
  if (pairedDeviceBtAddr == NULL) return;
  if (esp_bt_gap_get_bond_device_list(&count, pairedDeviceBtAddr) == ESP_OK) {
    for (int i = 0; i < count; i++) {
      esp_bt_gap_remove_bond_device(pairedDeviceBtAddr[i]);
    }
  }
  free(pairedDeviceBtAddr);
  Serial.println("Pairing memory cleared successfully.");
}

void triggerBuzzer(int durationMs) {
  digitalWrite(BUZZER_PIN, HIGH);
  buzzerEndTime = millis() + durationMs;
}

void updateBuzzer() {
  if (millis() > buzzerEndTime) { digitalWrite(BUZZER_PIN, LOW); }
}
