#include <Encoder.h>

// ================= ENCODERS =================
Encoder encM1(10, 11); // FL
Encoder encM2(9, 8);   // FR
Encoder encM3(7, 6);   // RL
Encoder encM4(4, 5);   // RR

Encoder Dead1(28, 29); // X axis
Encoder Dead2(36, 37); // Y axis

// ================= CONSTANTS =================
const float MOTOR_PPR = 7.0;
const float GEAR_RATIO = 19.2;
const float MTICKS_PER_REV = (MOTOR_PPR * 4.0) * GEAR_RATIO; // 537.6

const float Dead_PPR = 2000.0;
const float DTICKS_PER_REV = Dead_PPR;

// Robot geometry
float L = 0.21;
float W = 0.29;
float R = L + W;

float MotorR = 0.05;
float DeadR  = 0.03;

// Timing
unsigned long lastTime = 0;
const int INTERVAL = 20; // ms

// ================= STATE =================
long lastM1 = 0, lastM2 = 0, lastM3 = 0, lastM4 = 0;
long lastD1 = 0, lastD2 = 0;

// Odometry pose
float x = 0, y = 0, theta = 0;
float x_dead = 0;
float y_dead = 0;

// ================= SETUP =================
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("=== Mecanum + Deadwheel Test ===");
}

// ================= LOOP =================
void loop() {
  if (millis() - lastTime >= INTERVAL) {
    float dt = (millis() - lastTime) / 1000.0;
    lastTime = millis();

    // ===== READ ENCODERS =====
    long m1 = encM1.read();
    long m2 = encM2.read();
    long m3 = encM3.read();
    long m4 = encM4.read();

    long d1 = Dead1.read();
    long d2 = Dead2.read();

    // ===== DELTA =====
    long dm1 = m1 - lastM1;
    long dm2 = m2 - lastM2;
    long dm3 = m3 - lastM3;
    long dm4 = m4 - lastM4;

    long dd1 = d1 - lastD1;
    long dd2 = d2 - lastD2;

    lastM1 = m1;
    lastM2 = m2;
    lastM3 = m3;
    lastM4 = m4;
    lastD1 = d1;
    lastD2 = d2;

    // ===== DISTANCE PER TICK =====
    float motor_scale = (2 * PI * MotorR) / MTICKS_PER_REV;
    float dead_scale  = (2 * PI * DeadR) / DTICKS_PER_REV;

    // ===== WHEEL DISTANCES =====
    float dFL = dm1 * motor_scale;
    float dFR = dm2 * motor_scale;
    float dRL = dm3 * motor_scale;
    float dRR = dm4 * motor_scale;

    // ===== MECANUM ODOMETRY =====
    float vx = (dFL + dFR + dRL + dRR) / 4.0;
    float vy = (-dFL + dFR + dRL - dRR) / 4.0;
    float dtheta = (-dFL + dFR - dRL + dRR) / (4.0 * R);

    // Update pose
    theta += dtheta;

    float dx = vx * cos(theta) - vy * sin(theta);
    float dy = vx * sin(theta) + vy * cos(theta);

    x += dx;
    y += dy;

// ===== DEAD WHEEL ODOMETRY (POSE) =====

// Local robot frame movement
float dx_local = dd1 * dead_scale; // forward
float dy_local = dd2 * dead_scale; // sideways

// Use theta from mecanum (or IMU ideally)
float dx_global = dx_local * cos(theta) - dy_local * sin(theta);
float dy_global = dx_local * sin(theta) + dy_local * cos(theta);

// Integrate
x_dead += dx_global;
y_dead += dy_global;

    // ===== PRINT DEBUG =====
    Serial.println("-----");

    Serial.print("Motor ticks: ");
    Serial.print(m1); Serial.print(" ");
    Serial.print(m2); Serial.print(" ");
    Serial.print(m3); Serial.print(" ");
    Serial.println(m4);

    Serial.print("Dead ticks: ");
    Serial.print(d1); Serial.print(" ");
    Serial.println(d2);

    Serial.printf("FL: %.5f | FR: %.5f | RL: %.5f | RR: %.5f\n",
              dFL, dFR, dRL, dRR);
              
    Serial.print("Mecanum Pose -> X: ");
    Serial.print(x, 4);
    Serial.print(" Y: ");
    Serial.print(y, 4);
    Serial.print(" Theta: ");
    Serial.println(theta, 4);

    Serial.print("Deadwheel delta -> X: ");
    Serial.print(x_dead, 4);
    Serial.print(" Y: ");
    Serial.println(y_dead, 4);
  }
}