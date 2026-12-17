#include <Wire.h>

const int ax_offset = -791;
const int ay_offset = -5;
const int az_offset = -1391;

#define MPU 0x68

int16_t lees16bit() {
  uint16_t hoog = Wire.read();
  uint16_t laag = Wire.read();
  return (int16_t)((hoog << 8) | laag);
}

void setup() {
  Serial.begin(115200);

  Wire.begin(21, 22);
  Wire.setClock(400000);

  // MPU6050 wakker maken
  Wire.beginTransmission(MPU);
  Wire.write(0x6B);
  Wire.write(0);
  Wire.endTransmission(true);

  // Accelerometer op +/- 2g
  Wire.beginTransmission(MPU);
  Wire.write(0x1C);
  Wire.write(0);
  Wire.endTransmission(true);

  delay(500);
}

void loop() {
  Wire.beginTransmission(MPU);
  Wire.write(0x3B);
  Wire.endTransmission(false);

  if (Wire.requestFrom(MPU, 14, true) == 14) {

    int16_t ax = lees16bit();
    int16_t ay = lees16bit();
    int16_t az = lees16bit();

    // Temperatuur overslaan
    lees16bit();

    // Gyroscoop overslaan
    lees16bit();
    lees16bit();
    lees16bit();

    // Offsets toepassen
    ax -= ax_offset;
    ay -= ay_offset;
    az -= az_offset;

    Serial.print("AX: ");
    Serial.print(ax);

    Serial.print(" | AY: ");
    Serial.print(ay);

    Serial.print(" | AZ: ");
    Serial.println(az);
  }

  delay(200);
}
