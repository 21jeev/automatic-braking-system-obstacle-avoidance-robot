/*
  Sensor + Servo test (motors NOT used)
  Power the Arduino from USB only. Open Serial Monitor at 9600.
  Put a flat hard object (book/wall) about 20-30 cm in front of the sensor.
*/
#include <Servo.h>

#define TRIG_PIN A2   // Trig wire goes to A2
#define ECHO_PIN A3   // Echo wire goes to A3

Servo s;
int angles[] = {100, 30, 100, 170};   // center, right, center, left
int idx = 0;

void setup() {
  Serial.begin(9600);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  s.attach(10);          // SER1 = pin 10 (try 9 if your servo is on SER2)
}

void loop() {
  s.write(angles[idx]);
  Serial.print("Servo angle: ");
  Serial.println(angles[idx]);
  delay(800);            // give the servo time to move

  for (int i = 0; i < 5; i++) {
    digitalWrite(TRIG_PIN, LOW);
    delayMicroseconds(2);
    digitalWrite(TRIG_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG_PIN, LOW);

    long us = pulseIn(ECHO_PIN, HIGH, 30000);
    Serial.print("  echo us: ");
    Serial.print(us);
    Serial.print("  cm: ");
    if (us == 0) Serial.println("NO ECHO");
    else Serial.println(us * 0.034 / 2);
    delay(100);
  }

  idx = (idx + 1) % 4;
}
