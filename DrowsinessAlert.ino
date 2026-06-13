#include <Wire.h>
#include <MPU6050.h>
MPU6050 mpu;
#define SW_PIN 8
#define LED_PIN 2
#define LVB_PIN 6
#define RVB_PIN 5
#define BUZZER_PIN 13
float tiltThreshold = 5.0;
bool DEBUG = false;
bool antiSleepMode = false;
bool lastSwitchState = HIGH;
unsigned long previousMillis = 0;
bool toggleState = false;
float Q_angle = 0.001;
float Q_bias = 0.003;
float R_measure = 0.03;
float angle = 0;
float bias = 0;
float rate = 0;
float P[2][2] = {{0, 0}, {0, 0}};
float kalmanUpdate(float newAngle, float newRate, float dt) {
rate = newRate - bias;
angle += dt * rate;
P[0][0] += dt * (dt*P[1][1] - P[1][0] - P[0][1] + Q_angle);
P[0][1] -= dt * P[1][1];
P[1][0] -= dt * P[1][1];
P[1][1] += Q_bias * dt;
float S = P[0][0] + R_measure;
float K[2];
K[0] = P[0][0] / S;
K[1] = P[1][0] / S;
float y = newAngle - angle;
angle += K[0] * y;
bias += K[1] * y;
float P00_temp = P[0][0];
float P01_temp = P[0][1];
P[0][0] -= K[0] * P00_temp;
P[0][1] -= K[0] * P01_temp;
P[1][0] -= K[1] * P00_temp;
P[1][1] -= K[1] * P01_temp;
return angle;
}
int16_t ax, ay, az, gx, gy, gz;
unsigned long lastTime;
void setup() {
Wire.begin();
Serial.begin(9600);
pinMode(SW_PIN, INPUT_PULLUP);
pinMode(LED_PIN, OUTPUT);
pinMode(LVB_PIN, OUTPUT);
pinMode(RVB_PIN, OUTPUT);
pinMode(BUZZER_PIN, OUTPUT);
mpu.initialize();
if (!mpu.testConnection()) {
Serial.println("MPU FAIL");
while (1);
}
digitalWrite(BUZZER_PIN, HIGH);
delay(1000);
digitalWrite(BUZZER_PIN, LOW);
Serial.println("System Ready");
lastTime = millis();
}
void loop() {
handleSwitch();
if (antiSleepMode) {
antiSleepModeRun();
} else {
tiltModeRun();
}
}
void handleSwitch() {
static bool lastStableState = HIGH;
static bool lastReading = HIGH;
static unsigned long lastDebounceTime = 0;
const unsigned long debounceDelay = 50;
bool reading = digitalRead(SW_PIN);
if (reading != lastReading) {
lastDebounceTime = millis();
}
if ((millis() - lastDebounceTime) > debounceDelay) {
if (lastStableState == HIGH && reading == LOW) {
antiSleepMode = !antiSleepMode;
toggleState = false;
previousMillis = millis();
}
lastStableState = reading;
}
lastReading = reading;
}
void antiSleepModeRun() {
digitalWrite(LED_PIN, HIGH);
if (millis() - previousMillis >= (toggleState ? 100 : 500)) {
previousMillis = millis();
toggleState = !toggleState;
}
digitalWrite(LVB_PIN, toggleState);
digitalWrite(RVB_PIN, toggleState);
digitalWrite(BUZZER_PIN, toggleState);
}
void tiltModeRun() {
digitalWrite(LED_PIN, LOW);
mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
float dt = (millis() - lastTime) / 1000.0;
lastTime = millis();
float accAngle = atan2(ay, az) * 180 / PI;
float gyroRate = gx / 131.0;
float filteredAngle = kalmanUpdate(accAngle, gyroRate, dt);
if (DEBUG) {
Serial.println(filteredAngle);
}
bool leftTilt = filteredAngle > tiltThreshold;
bool rightTilt = filteredAngle < -tiltThreshold;
if (leftTilt || rightTilt) {
if (millis() - previousMillis >= (toggleState ? 200 : 100)) {
previousMillis = millis();
toggleState = !toggleState;
}
digitalWrite(LED_PIN, toggleState);
digitalWrite(BUZZER_PIN, toggleState);
digitalWrite(LVB_PIN, leftTilt ? toggleState : LOW);
digitalWrite(RVB_PIN, rightTilt ? toggleState : LOW);
} else {
digitalWrite(LVB_PIN, LOW);
digitalWrite(RVB_PIN, LOW);
digitalWrite(BUZZER_PIN, LOW);
digitalWrite(LED_PIN, LOW);
}
}