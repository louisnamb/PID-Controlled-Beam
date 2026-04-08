#include <ESP32Servo.h>

struct BeamState {
  int target_angle;
  float curr_dist;
  int curr_angle;
};

Servo servo1;
int buttonState;
bool pressed = true;
int lastbtnstate = HIGH;
const int buttonPin = 38;
static const int servoPin = 21;
const int trigPin = 5;
const int echoPin = 18;

//define sound speed in cm/uS
#define SOUND_SPEED 0.034

long duration;
float distanceCm;
float mid_beam = 14.69;
float dt = 0.05;
float integral = 0.0;
float derivative = 0.0;
float error = 0.0;
float prev_error = 0.0;
BeamState beam = {100, 0.0, 100};
/* //////// PID Constants //////// */
float K_p = 13.0;
float K_i = 0.5;
float K_d = 1.0;

void setup() {
  Serial.begin(115200); // Starts the serial communication
  servo1.attach(servoPin);
  pinMode(trigPin, OUTPUT); // Sets the trigPin as an Output
  pinMode(echoPin, INPUT); // Sets the echoPin as an Input
  pinMode(buttonPin, INPUT);
}

float distance_detected(void)
{
  // Clears the trigPin
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  // Sets the trigPin on HIGH state for 10 micro seconds
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  
  // Reads the echoPin, returns the sound wave travel time in microseconds
  // Wait only 30000 microseconds (30ms), which is enough for ~5 meters
  duration = pulseIn(echoPin, HIGH, 30000);
  
  // Calculate the distance
  distanceCm = duration * SOUND_SPEED/2;
  
  // Prints the distance in the Serial Monitor
  Serial.print("--------\n\nnew Distance : ");
  Serial.println(distanceCm);
  return (distanceCm);
}

void rotate_beam(BeamState *beam)
{
//  delay(50);
  int target = beam->target_angle;
  Serial.print(" current angle: ");
  Serial.print(beam->curr_angle);
  Serial.print(" target angle: ");
  Serial.println(beam->target_angle);
  servo1.write(target);
  beam->curr_angle = target;
  return ;
}

void  constrain_angle(BeamState *beam)
{
  if (beam->target_angle < 0) 
  {
    Serial.print("Option 1");
    beam->target_angle = 20;
  }
  else if (beam->target_angle > 180)// || beam->curr_dist < 9.0)
  {
    Serial.print("Option 2");
    beam->target_angle = 160;
  }
  else
    Serial.print("Option 3");
  rotate_beam(beam);
  return ;
}

void loop() {
  buttonState = digitalRead(buttonPin);
  if (buttonState == LOW && lastbtnstate == HIGH) {
    pressed = !pressed;
    delay(50);
  }
  lastbtnstate = buttonState;
  if (pressed)
  {
    if (Serial.available() > 0) {
      K_d = Serial.parseFloat();
      Serial.readStringUntil('\n');  // Clear the rest of the line
      Serial.print("K_d updated to: ");
      Serial.println(K_d);
    }
    beam.curr_dist = distance_detected();
    error = mid_beam - beam.curr_dist;
    derivative = (error - prev_error) / dt;
  //  if (error <= 5 && error >= -5)
    integral = integral + error * dt;
    beam.target_angle = K_p * error + K_i * integral + K_d * derivative;
    Serial.print("proportional: ");
    Serial.print(error);
    Serial.print(" Integral: ");
    Serial.print(integral);
    Serial.print(" Derivative: ");
    Serial.print(derivative);
    Serial.print("\n\nK_p: ");
    Serial.print(K_p);
    Serial.print(" K_i: ");
    Serial.print(K_i);
    Serial.print(" K_d: ");
    Serial.print(K_d);
    prev_error = error;
    Serial.print("\n\ntarget angle: ");
    Serial.println(beam.target_angle);
    constrain_angle(&beam);
  }
}

/*
Servo position is 180, ball falls to wall
Servo position is 0, ball falls to sensor
*/

// 5.9 ball touch sensor
// 22.64 ball on otherside wall  
// middle is 14.69 or 14
// servo pos 100 is approx. neutral