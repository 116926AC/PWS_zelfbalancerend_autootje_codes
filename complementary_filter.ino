#include <Wire.h>

// Accelerometer offsets
const int ax_offset = -180;
const int ay_offset = 2021;
const int az_offset = 955;

// Gyro offsets
const int gx_offset = -399;

float hoek = 0;

unsigned long vorigeTijd;

void setup() {

  Serial.begin(9600);
  Wire.begin();

  Wire.beginTransmission(0x68);
  Wire.write(0x6B);
  Wire.write(0);
  Wire.endTransmission(true);

  vorigeTijd = millis();

  Serial.println("Complementary Filter Test");
}

void loop() {

  Wire.beginTransmission(0x68);
  Wire.write(0x3B);
  Wire.endTransmission(false);

  Wire.requestFrom(0x68, 14, true);

  int16_t ax = Wire.read() << 8 | Wire.read();
  int16_t ay = Wire.read() << 8 | Wire.read();
  int16_t az = Wire.read() << 8 | Wire.read();

  Wire.read();
  Wire.read();

  int16_t gx = Wire.read() << 8 | Wire.read();

  Wire.read();
  Wire.read();
  Wire.read();
  Wire.read();

  // Offsets
  ax -= ax_offset;
  ay -= ay_offset;
  az -= az_offset;

  gx -= gx_offset;

  // Accelerometer hoek
  float accRoll =
      atan2(ay, sqrt((long)ax * ax + (long)az * az))
      * 180.0 / PI;

  // Tijd berekenen
  unsigned long huidigeTijd = millis();

  float dt =
      (huidigeTijd - vorigeTijd) / 1000.0;

  vorigeTijd = huidigeTijd;

  // Gyro snelheid in graden/s
  float gyroSnelheid = gx / 131.0;

  // Complementary filter
  hoek =
      0.98 * (hoek + gyroSnelheid * dt)
    + 0.10 * accRoll;

  Serial.print("AccRoll: ");
  Serial.print(accRoll, 2);

  Serial.print("  GX: ");
  Serial.print(gx);

  Serial.print("  Hoek: ");
  Serial.println(hoek, 2);
  Serial.print(" GX=");
  Serial.print(gx);
  Serial.print(" GyroSnelheid=");
  Serial.print(gyroSnelheid);
  Serial.print(" dt=");
  Serial.println(dt,4);

  
}