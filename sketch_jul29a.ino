#include <ESP32Servo.h>
#include <stdlib.h>
#include <stdint.h>
#include <math.h>

Servo myServo;

#define MIN_ANGLE 30
#define MAX_ANGLE 150
#define SOUND_SPEED_CM_PER_US 0.0343
// Pin constants
#define SERVOPIN 16
#define TRIGPIN 12
#define ECHOPIN 13
#define SETPOINT 17.0

// Variable constants
unsigned long previousMillis = 0;
unsigned long sampleInterval = 20;
unsigned long now;
bool isRunning = false;
float lastReading = -9999.0;       // Imanglesible initial value so first loop never triggers
int stuckCount = 0;                // Counts how many times in a row the value stayed the same
const int MAX_STUCK = 3;           // Reverse after 3 consecutive identical readings
const int STUCK_TOLERANCE = 2; // Use 0.0 for exact integers, or ~0.05 for noisy floats

// Variables
unsigned char angle = 55;
float curr_distance;
float isZeroSum = 0.00;
int step = 1;
float alpha = 0.3f;
float y = 0.0f;
bool initialized = false;
float prevDist = 0.0;

float error = 0.0;
float proportional = 0.0;
float integral = 0.0;
float derivative = 0.0;
float previous_error = 0.0;
float output = 0.0;

float Kp = 0.9;
float Ki = 0.05;
float Kd = 0.3;

float updateEma(float x) {
  if (!initialized) {
    y = x;
    initialized = true;
    return y;
  }
  if (x == 0.0)
    return (0.0);
  y = alpha * x + (1.0f - alpha) * y;
  return y;
}

void setup() {
  Serial.begin(115200);
  delay(1000); // Give Serial Monitor time to connect
  
  ESP32PWM::allocateTimer(0);
  myServo.setPeriodHertz(50);
  myServo.attach(SERVOPIN, 500, 2400);
  pinMode(TRIGPIN, OUTPUT);
  pinMode(ECHOPIN, INPUT);
}

float getDistance() {
  digitalWrite(TRIGPIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIGPIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIGPIN, LOW);
  long duration = pulseIn(ECHOPIN, HIGH, 4000);
  float distanceCm = (duration <= 0.0) ? prevDist : ((duration * SOUND_SPEED_CM_PER_US) / 2.0);
  distanceCm = constrain(distanceCm, 0.00, 32.0);
  distanceCm = updateEma(distanceCm);
  prevDist = distanceCm;
  return distanceCm;
}

unsigned char PID_control(float dist)
{
  error = dist - SETPOINT;
  proportional = error;
  integral += error * 0.02;
  derivative = (error - previous_error) / 0.02;
  output = Kp * proportional + Ki * integral + Kd * derivative + 90;
  previous_error = error;
  delay(2);
  Serial.print("error: ");
  Serial.print(error);
  Serial.print(" Kp ");
  Serial.print(Kp);
  Serial.print(" Ki ");
  Serial.print(Ki);
  Serial.print(" Kd ");
  Serial.print(Kd);
  output = constrain(output, MIN_ANGLE, MAX_ANGLE);
  Serial.print(" output ");
  Serial.println(output);
  return (output);
}

void loop()
{
    now = millis();
    // Check if a command was sent over Serial
    if (Serial.available() > 0) {
      char command = Serial.read();
      if (command == 'x')
        myServo.write(MAX_ANGLE); // move to max angle
      else if (command == 'n')
        myServo.write(MIN_ANGLE); // move to min angle
      else if (command == 'r') // move to 90 deg
        myServo.write(90);
      else if (command == 's' || command == 'S') { // stop
        isRunning = false;
      } 
      else if (command == 'g' || command == 'G') { // go
        isRunning = true;
      }
      else if (command == 'p') { // Kp gain
        Kp = Serial.parseFloat(); // Only runs when you type something like "p1.5"
      //  Serial.print("Updated Kp to: ");
      //  Serial.println(Kp);
      }
      else if (command == 'i') { // Ki gain
        Ki = Serial.parseFloat(); // Only runs when you type something like "p1.5"
      //  Serial.print("Updated Kp to: ");
      //  Serial.println(Kp);
      }
      else if (command == 'd') { // Kd gain
        Kd = Serial.parseFloat(); // Only runs when you type something like "p1.5"
      //  Serial.print("Updated Kp to: ");
      //  Serial.println(Kp);
      }
      else if (command == 'l' || command == 'L') { // set your own angle
        float ang = Serial.parseFloat(); // Only runs when you type something like "p1.5"
      //  Serial.print("Updated Kp to: ");
      //  Serial.println(Kp);
        myServo.write(ang);
      }
      // Clear out leftover newline/carriage return characters
      while (Serial.available() > 0) {
        Serial.read();
      }
    }
    if (isRunning)
    {
      // Servo calibration
      if ((now - previousMillis) >= sampleInterval)
      {
        previousMillis = now;
        curr_distance = getDistance();
        angle = PID_control(curr_distance);
        myServo.write(angle);
      }
    }
}
