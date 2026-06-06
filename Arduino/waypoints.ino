#include <TinyGPS++.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_HMC5883_U.h>

TinyGPSPlus gps;

Adafruit_HMC5883_Unified mag = Adafruit_HMC5883_Unified(12345); // Compass
const float COMPASS_OFFSET = -90;

// l298n... don't use probably
int ENA1 = 2;
int ENB1 = 3;
int FL1 = 4;
int FL2 = 5;
int FR1 = 6;
int FR2 = 7;

int ENA3 = 44;
int ENB3 = 45;
int ML1 = 48;
int ML2 = 49;
int MR1 = 50;
int MR2 = 51;

int ENA2 = 8;
int ENB2 = 9;
int BL1 = 10;
int BL2 = 11;
int BR1 = 12;
int BR2 = 13;

// WAYPOINTS
struct Waypoint {
  double lat;
  double lon;
};

// REPLACE W/ UR VALS
Waypoint waypoints[] = {
  {, },
  {, }
};

const int NUM_WAYPOINTS = sizeof(waypoints) / sizeof(waypoints[0]);

int currWaypoint = 0;

// STATES
enum RoverState {
  IDLE,
  TURN_TO_WAYPOINT,
  DRIVE_FORWARD,
  WAYPOINT_REACHED,
  DONE
};

RoverState state = TURN_TO_WAYPOINT;

const float WAYPOINT_RADIUS = 4.0; // m

const int DRIVE_SPEED = 255;
const int TURN_SPEED = 255;

const float TURN_THRESHOLD = 5.0;

double currentLat;
double currentLon;

double targetBearing;
double currHeading;

double headingError;
double distToWaypoint;

void setup() {
  Serial.begin(115200);
  Serial1.begin(9600); // GPS on Serial1

  // Compass
  if (!mag.begin()) {
    Serial.println("HMC5883L not detected");
    while (1);
  }

  setupMotors();
  Serial.println("ROVER STARTED");
}

void loop() {
  updateGPS();

  if (!gps.location.isValid()) {
    stopMotors();
    return;
  }

  updateCompass();
  computeNav();
  runFSM();
}

void runFSM() {
  switch (state) {
    case IDLE:
      stopMotors();
      break;

    case TURN_TO_WAYPOINT:
      if (abs(headingError) < TURN_THRESHOLD) {
        stopMotors();
        state = DRIVE_FORWARD;
        Serial.println("ALIGNED -> DRIVE");
      }
      else {
        if (headingError > 0) {
          turnRight(TURN_SPEED);
        }
        else {
          turnLeft(TURN_SPEED);
        }
      }

      break;

    case DRIVE_FORWARD:
      if (distToWaypoint < WAYPOINT_RADIUS) {
        stopMotors();
        state = WAYPOINT_REACHED;
        Serial.println("WAYPOINT REACHED");
      }
      else {
        // Turn while driving
        if (headingError > TURN_THRESHOLD) {
          softRight();
        }
        else if (headingError < -TURN_THRESHOLD) {
          softLeft();
        }
        else {
          forward(DRIVE_SPEED);
        }
      }

      break;

    case WAYPOINT_REACHED:
      currWaypoint++;

      if (currWaypoint >= NUM_WAYPOINTS) {
        state = DONE;
        Serial.println("DONE");
      }
      else {
        state = TURN_TO_WAYPOINT;
        Serial.print("NEXT WAYPOINT: ");
        Serial.println(currWaypoint);
      }

      break;

    case DONE:
      stopMotors();
      break;
  }
}

void computeNav() {
  Waypoint target = waypoints[currWaypoint];

  distToWaypoint = TinyGPSPlus::distanceBetween(
    currentLat,
    currentLon,
    target.lat,
    target.lon
  );

  targetBearing = TinyGPSPlus::courseTo(
    currentLat,
    currentLon,
    target.lat,
    target.lon
  );

  headingError = targetBearing - currHeading;

  if (headingError > 180) headingError -= 360;
  if (headingError < -180) headingError += 360;

  // Debug
  Serial.print("WP: ");
  Serial.print(currWaypoint);

  Serial.print("Dist: ");
  Serial.print(distToWaypoint);

  Serial.print("Heading: ");
  Serial.print(currHeading);

  Serial.print("Target: ");
  Serial.print(targetBearing);

  Serial.print("Error: ");
  Serial.println(headingError);
}

void updateGPS() {
  while (Serial1.available()) {
    gps.encode(Serial1.read());
  }

  if (gps.location.isUpdated()) {
    currentLat = gps.location.lat();
    currentLon = gps.location.lng();
  }
}

void updateCompass() {
  sensors_event_t event;
  mag.getEvent(&event);

  float heading = atan2(event.magnetic.y, event.magnetic.x);

  heading *= 180 / PI;
  if (heading < 0) heading += 360;

  heading += COMPASS_OFFSET;

  if (heading < 0) heading += 360;
  if (heading >= 360) heading -= 360;

  currHeading = heading;
}

void setupMotors() {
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

  pinMode(ENA3, OUTPUT);
  pinMode(ENB3, OUTPUT);
  pinMode(ML1, OUTPUT);
  pinMode(ML2, OUTPUT);
  pinMode(MR1, OUTPUT);
  pinMode(MR2, OUTPUT);
}

void forward(int speed) {
  leftSide(-speed);
  rightSide(-speed);
}

void turnLeft(int speed) {
  leftSide(speed);
  rightSide(-speed);
}

void turnRight(int speed) {
  leftSide(-speed);
  rightSide(speed);
}

void softLeft() {
  leftSide(100);
  rightSide(255);
}

void softRight() {
  leftSide(255);
  rightSide(100);
}

void stopMotors() {
  leftSide(0);
  rightSide(0);
}

void leftSide(int speed) {
  setMotorSpeed(ENA1, FL1, FL2, speed);
  setMotorSpeed(ENA2, BL1, BL2, speed);
  setMotorSpeed(ENA3, ML1, ML2, speed);
}

void rightSide(int speed) {
  setMotorSpeed(ENB1, FR1, FR2, speed);
  setMotorSpeed(ENB2, BR1, BR2, speed);
  setMotorSpeed(ENB3, MR1, MR2, speed);
}

void setMotorSpeed(int enPin, int m1Pin, int m2Pin, int speed) {
  if (speed > 0) {
    digitalWrite(m1Pin, LOW);
    digitalWrite(m2Pin, HIGH);
  }
  else if (speed < 0) {
    digitalWrite(m1Pin, HIGH);
    digitalWrite(m2Pin, LOW);

    speed = -speed;
  }
  else {
    digitalWrite(m1Pin, LOW);
    digitalWrite(m2Pin, LOW);
  }

  analogWrite(enPin, constrain(speed, 0, 255));
}
