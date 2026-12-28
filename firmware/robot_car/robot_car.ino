// Robot car firmware: Arduino Uno, two-motor driver, ultrasonic sensor, 3 line sensors.
//
// Serial, 115200 baud, one command per line:
//   M,<left>,<right>   set motor speeds, -255..255
//   ?                  reply "S,<distance_cm>,<left>,<center>,<right>"
//                      distance is -1 when there is no echo
//
// The motors stop on their own if no M command arrives for 500 ms.

const int LEFT_FWD = 3, LEFT_REV = 5, RIGHT_FWD = 6, RIGHT_REV = 9;
const int TRIG = 7, ECHO = 8;
const unsigned long WATCHDOG_MS = 500;
const unsigned long ECHO_TIMEOUT_US = 12000;  // about 2 m

char line[24];
byte len = 0;
unsigned long lastMotor = 0;

void drive(int fwd, int rev, int speed) {
  speed = constrain(speed, -255, 255);
  analogWrite(fwd, speed > 0 ? speed : 0);
  analogWrite(rev, speed < 0 ? -speed : 0);
}

void setMotors(int left, int right) {
  drive(LEFT_FWD, LEFT_REV, left);
  drive(RIGHT_FWD, RIGHT_REV, right);
}

long distanceCm() {
  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  unsigned long us = pulseIn(ECHO, HIGH, ECHO_TIMEOUT_US);
  return us == 0 ? -1 : (long)(us / 58);
}

void handle(char *cmd) {
  if (cmd[0] == '?') {
    Serial.print("S,");
    Serial.print(distanceCm());
    for (int pin = A0; pin <= A2; pin++) {
      Serial.print(',');
      Serial.print(analogRead(pin));
    }
    Serial.println();
  } else if (cmd[0] == 'M' && cmd[1] == ',') {
    char *comma = strchr(cmd + 2, ',');
    if (!comma) return;
    setMotors(atoi(cmd + 2), atoi(comma + 1));
    lastMotor = millis();
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(LEFT_FWD, OUTPUT);
  pinMode(LEFT_REV, OUTPUT);
  pinMode(RIGHT_FWD, OUTPUT);
  pinMode(RIGHT_REV, OUTPUT);
  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);
  setMotors(0, 0);
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      line[len] = '\0';
      handle(line);
      len = 0;
    } else if (c != '\r' && len < sizeof(line) - 1) {
      line[len++] = c;
    }
  }
  if (millis() - lastMotor > WATCHDOG_MS) setMotors(0, 0);
}
