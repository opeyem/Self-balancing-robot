#include "Wire.h"
#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"

MPU6050 mpu;

#define IN1 8
#define IN2 9
#define ENA 5

#define IN3 10
#define IN4 11
#define ENB 6

float setAngle = 0;
float ypr[3];
float pitch;

float Kp = 40.0;    // Tune these values to improve stability
float Ki = 5.0;
float Kd = 4.5;

float error, previous_error = 0;
float pid, pTerm, iTerm, dTerm;
unsigned long prevTime, currTime;
float elapsedTime;

bool dmpReady = false;
uint16_t packetSize;
uint8_t fifoBuffer[64];

void setup() {
  Serial.begin(115200);
  Wire.begin();

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENA, OUTPUT);

  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENB, OUTPUT);

  Serial.println("Initializing MPU...");
  mpu.initialize();
  delay(200);

  if (mpu.dmpInitialize() == 0) {
    mpu.setDMPEnabled(true);
    dmpReady = true;
    packetSize = mpu.dmpGetFIFOPacketSize();
    Serial.println("MPU Ready!");
  } else {
    Serial.println("MPU Initialization Failed!");
    while (1);
  }

  prevTime = millis();
}

void loop() {
  if (!dmpReady) return;

  if (mpu.dmpGetCurrentFIFOPacket(fifoBuffer)) {
    Quaternion q; VectorFloat gravity;
    mpu.dmpGetQuaternion(&q, fifoBuffer);
    mpu.dmpGetGravity(&gravity, &q);
    mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);

    pitch = ypr[1] * 180/M_PI;

    currTime = millis();
    elapsedTime = (currTime - prevTime) / 1000.0;
    prevTime = currTime;

    error = pitch - setAngle;

    pTerm = Kp * error;
    iTerm += Ki * error * elapsedTime;
    dTerm = Kd * (error - previous_error) / elapsedTime;

    pid = pTerm + iTerm + dTerm;
    previous_error = error;

    driveMotors(pid);
  }
}

void driveMotors(float pidValue) {
  int motorSpeed = abs(pidValue);
  if (motorSpeed > 255) motorSpeed = 255;

  if (pidValue > 0) {
    // Move motors forward
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, motorSpeed);

    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, motorSpeed);

  } else {
    // Move motors backward
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    analogWrite(ENA, motorSpeed);

    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
    analogWrite(ENB, motorSpeed);
  }
}
