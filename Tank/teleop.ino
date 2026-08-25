int ENA1 = 3;
int ENB1 = 5;
int FL1 = 4;
int FL2 = 7;
int FR1 = 2;
int FR2 = 6;

int ENA2 = 10;
int ENB2 = 9;
int BL1 = 11;
int BL2 = 12;
int BR1 = 8;
int BR2 = 13;

int fbSpeed = 0;
int turnSpeed = 0;

const byte fbPin = A0;
const byte turnPin = A1;

void setup() {
  pinMode(fbPin, INPUT);
  pinMode(turnPin, INPUT);

  pinMode(ENA1, OUTPUT);
  pinMode(ENB1, OUTPUT);
  pinMode(FL1, OUTPUT);
  pinMode(FL2, OUTPUT);
  pinMode(FR1, OUTPUT);
  pinMode(FR2, OUTPUT);

  pinMode(ENA2, OUTPUT);
  pinMode(ENB2, OUTPUT);
  pinMode(BL1, OUTPUT);
  pinMode(BL2, OUTPUT);
  pinMode(BR1, OUTPUT);
  pinMode(BR2, OUTPUT);
}

void loop() {
  int fbValue = pulseIn(fbPin, HIGH, 30000);
  int turnValue = pulseIn(turnPin, HIGH, 30000);

  if (fbValue > 1530) {
    fbSpeed = map(fbValue, 1530, 2000, 0, 255);
  } else if (fbValue < 1470) {
    fbSpeed = map(fbValue, 1000, 1470, -255, 0);
  } else {
    fbSpeed = 0;
  }

  if (turnValue > 1530) {
    turnSpeed = map(turnValue, 1530, 2000, 0, 255);
  } else if (turnValue < 1470) {
    turnSpeed = map(turnValue, 1000, 1470, -255, 0);
  } else {
    turnSpeed = 0;
  }

  fbSpeed = constrain(fbSpeed, -255, 255);
  turnSpeed = constrain(turnSpeed, -255, 255);

  int lSpeed = fbSpeed + turnSpeed;
  int rSpeed = fbSpeed - turnSpeed;

  setMotorSpeed(ENA1, FL1, FL2, lSpeed);
  setMotorSpeed(ENB1, FR1, FR2, rSpeed);
  setMotorSpeed(ENA2, BL1, BL2, lSpeed);
  setMotorSpeed(ENB2, BR1, BR2, rSpeed);

}

void setMotorSpeed(int enPin, int m1Pin, int m2Pin, int speed) {
  if (speed > 0) {
    digitalWrite(m1Pin, LOW);
    digitalWrite(m2Pin, HIGH);
  } else if (speed < 0) {
    digitalWrite(m1Pin, HIGH);
    digitalWrite(m2Pin, LOW);
    speed = -speed; // Make speed positive for PWM
  } else {
    digitalWrite(m1Pin, LOW);
    digitalWrite(m2Pin, LOW);
  }
  analogWrite(enPin, speed);
}
