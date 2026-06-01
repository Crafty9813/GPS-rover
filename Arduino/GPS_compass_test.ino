#include <TinyGPS++.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_HMC5883_U.h>

TinyGPSPlus gps;

Adafruit_HMC5883_Unified mag = Adafruit_HMC5883_Unified(12345);

double targetLat = ; // PUT LATITUDE
double targetLon = ; // PUT LONGITUDE

const float COMPASS_OFFSET = -90.0; // CHANGE

void setup() {
  Serial.begin(115200);
  Serial1.begin(9600);

  Serial.println("GPS + Compass Navigation Test");

  if (!mag.begin()) {
    Serial.println("HMC5883L NOT DETECTED");
    while (1);
  }

  Serial.println("HMC5883L OK");
}

void loop() {
  while (Serial1.available()) {
    gps.encode(Serial1.read());
  }

  if (!gps.location.isUpdated()) return;

  double currentLat = gps.location.lat();
  double currentLon = gps.location.lng();

  // COMPASS
  sensors_event_t event;
  mag.getEvent(&event);

  float heading = atan2(event.magnetic.y, event.magnetic.x);

  heading *= 180.0 / PI;

  if (heading < 0) heading += 360;

  heading += COMPASS_OFFSET;

  if (heading < 0) heading += 360;

  if (heading >= 360) heading -= 360;

  // GPS nav
  double distance = TinyGPSPlus::distanceBetween(currentLat, currentLon, targetLat, targetLon);

  double bearing = TinyGPSPlus::courseTo(currentLat, currentLon, targetLat, targetLon);

  double headingError = bearing - heading;

  if (headingError > 180) headingError -= 360;

  if (headingError < -180) headingError += 360;

  Serial.print("Latitude: ");
  Serial.println(currentLat, 6);

  Serial.print("Longitude: ");
  Serial.println(currentLon, 6);

  Serial.print("Satellites: ");
  Serial.println(gps.satellites.value());

  Serial.print("Distance (m): ");
  Serial.println(distance, 2);

  Serial.print("Target bearing: ");
  Serial.println(bearing, 1);

  Serial.print("Current heading: ");
  Serial.println(heading, 1);

  Serial.print("Heading error: ");
  Serial.println(headingError, 1);

  delay(1000);
}
