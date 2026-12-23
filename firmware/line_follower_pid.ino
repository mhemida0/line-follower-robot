/*
 * Autonomous PID Line Follower Robot
 * Author: Mohamed Ahmed Hemida (Mechatronics Engineering)
 *
 * Description:
 * 5-channel IR sensor array line-following robot with closed-loop PID control
 * driving differential DC motors via an L298N H-bridge motor driver.
 */

// ===================== PIN CONFIGURATION =====================
// 5-Channel IR Sensor Array (Left to Right; LOW/HIGH depends on module)
const uint8_t IR_PINS[5] = {A0, A1, A2, A3, A4};
const int     WEIGHTS[5] = {-2, -1, 0, 1, 2};

// L298N Motor Driver Pins
const uint8_t ENA = 5;   // Left motor PWM
const uint8_t IN1 = 6;
const uint8_t IN2 = 7;
const uint8_t IN3 = 8;
const uint8_t IN4 = 9;
const uint8_t ENB = 10;  // Right motor PWM

// ===================== PID TUNING CONSTANTS =====================
float Kp = 28.0;
float Ki = 0.0;
float Kd = 16.0;

const int BASE_SPEED = 145;
const int MAX_SPEED  = 230;

float error = 0, lastError = 0, integral = 0;

void setMotorSpeeds(int leftSpeed, int rightSpeed) {
  leftSpeed  = constrain(leftSpeed,  -MAX_SPEED, MAX_SPEED);
  rightSpeed = constrain(rightSpeed, -MAX_SPEED, MAX_SPEED);

  // Left Motor
  if (leftSpeed >= 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, leftSpeed);
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    analogWrite(ENA, -leftSpeed);
  }

  // Right Motor
  if (rightSpeed >= 0) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, rightSpeed);
  } else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
    analogWrite(ENB, -rightSpeed);
  }
}

void setup() {
  for (uint8_t i = 0; i < 5; i++) {
    pinMode(IR_PINS[i], INPUT);
  }
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENB, OUTPUT);

  Serial.begin(9600);
}

void loop() {
  int activeCount = 0;
  int weightedSum = 0;

  for (uint8_t i = 0; i < 5; i++) {
    // Assumes black line outputs HIGH (invert if your IR sensor outputs LOW on black)
    int state = digitalRead(IR_PINS[i]);
    if (state == HIGH) {
      weightedSum += WEIGHTS[i];
      activeCount++;
    }
  }

  if (activeCount > 0) {
    error = (float)weightedSum / activeCount;
  } else {
    // Retain last known turn direction when line is temporarily lost
    error = (lastError >= 0) ? 2.5 : -2.5;
  }

  integral += error;
  integral = constrain(integral, -50, 50);
  float derivative = error - lastError;
  lastError = error;

  float correction = (Kp * error) + (Ki * integral) + (Kd * derivative);

  int leftSpeed  = BASE_SPEED + (int)correction;
  int rightSpeed = BASE_SPEED - (int)correction;

  setMotorSpeeds(leftSpeed, rightSpeed);
}
