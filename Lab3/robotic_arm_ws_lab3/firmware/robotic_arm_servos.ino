#include <Servo.h>

Servo servo1;
Servo servo2;

const int SERVO1_PIN = 9;
const int SERVO2_PIN = 10;

int angle1 = 90;
int angle2 = 90;

void setup() {
  Serial.begin(115200);

  servo1.attach(SERVO1_PIN);
  servo2.attach(SERVO2_PIN);

  servo1.write(angle1);
  servo2.write(angle2);

  Serial.println("ROBOT_ARM_READY");
}

void loop() {
  if (Serial.available()) {
    String command = Serial.readStringUntil('\n');
    command.trim();

    int comma = command.indexOf(',');

    if (comma > 0) {
      int newAngle1 = command.substring(0, comma).toInt();
      int newAngle2 = command.substring(comma + 1).toInt();

      newAngle1 = constrain(newAngle1, 30, 150);
      newAngle2 = constrain(newAngle2, 30, 150);

      angle1 = newAngle1;
      angle2 = newAngle2;

      servo1.write(angle1);
      servo2.write(angle2);

      Serial.println("OK");
    }
  }
}
