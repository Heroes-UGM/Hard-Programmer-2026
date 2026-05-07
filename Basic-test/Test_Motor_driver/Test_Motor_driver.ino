// Define the motor control pins
const int motorPin1 = 16; // Controls one direction
const int motorPin2 = 17; // Controls the opposite direction

// Delay per PWM step to achieve ~3 seconds for 255 steps
// 3000 milliseconds / 255 steps = ~11.76 ms (we'll use 12 ms)
const int stepDelay = 12; 

void setup() {
  // Start Serial Communication
  Serial.begin(115200);
  // Give the serial port a moment to open
  delay(500); 
  Serial.println("--- Motor Test Starting ---");

  // Configure the motor pins as outputs
  pinMode(motorPin1, OUTPUT);
  pinMode(motorPin2, OUTPUT);
  
  // Ensure the motor is stopped at startup
  analogWrite(motorPin1, 0);
  analogWrite(motorPin2, 0);
}

void loop() {
  // ==========================================
  // 1. Counter-Clockwise (CCW): Speed Up
  // ==========================================
  Serial.println("1. CCW: Speeding Up...");
  for (int pwm = 0; pwm <= 255; pwm++) {
    analogWrite(motorPin1, pwm);
    analogWrite(motorPin2, 0);
    delay(stepDelay);
  }

  // ==========================================
  // 2. Counter-Clockwise (CCW): Slow Down
  // ==========================================
  Serial.println("2. CCW: Slowing Down...");
  for (int pwm = 255; pwm >= 0; pwm--) {
    analogWrite(motorPin1, pwm);
    analogWrite(motorPin2, 0);
    delay(stepDelay);
  }

  // ==========================================
  // 3. Stop for 1 Second
  // ==========================================
  Serial.println("3. Stopping for 3 Second...");
  analogWrite(motorPin1, 0);
  analogWrite(motorPin2, 0);
  delay(3000);

  // ==========================================
  // 4. Clockwise (CW): Speed Up
  // ==========================================
  Serial.println("4. CW: Speeding Up...");
  for (int pwm = 0; pwm <= 255; pwm++) {
    analogWrite(motorPin1, 0);
    analogWrite(motorPin2, pwm);
    delay(stepDelay);
  }

  // ==========================================
  // 5. Clockwise (CW): Slow Down
  // ==========================================
  Serial.println("5. CW: Slowing Down...");
  for (int pwm = 255; pwm >= 0; pwm--) {
    analogWrite(motorPin1, 0);
    analogWrite(motorPin2, pwm);
    delay(stepDelay);
  }

  // ==========================================
  // 6. Stop for 1 Second before repeating
  // ==========================================
  Serial.println("6. Stopping for 3 Second before restarting...\n");
  analogWrite(motorPin1, 0);
  analogWrite(motorPin2, 0);
  delay(3000);
}