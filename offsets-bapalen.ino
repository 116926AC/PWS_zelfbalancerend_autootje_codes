#include <Wire.h>
#include <math.h>

#define MPU 0x68

const int aantalMetingen = 2000;
const double zwaartekracht = 16384.0;

// Een 16-bit waarde uitlezen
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
  Wire.write(0x00);
  Wire.endTransmission(true);

  // Accelerometer instellen op +/- 2g
  Wire.beginTransmission(MPU);
  Wire.write(0x1C);
  Wire.write(0x00);
  Wire.endTransmission(true);

  delay(2000);

  Serial.println("MPU6050 KALIBRATIE");
  Serial.println("Leg de sensor plat met Z-as omhoog.");
  Serial.println("Houd de sensor volledig stil.");
  Serial.println("Kalibratie begint over 5 seconden...");

  delay(5000);

  double somAx = 0;
  double somAy = 0;
  double somAz = 0;

  int geldig = 0;

  for (int i = 0; i < aantalMetingen; i++) {

    Wire.beginTransmission(MPU);
    Wire.write(0x3B);
    Wire.endTransmission(false);

    if (Wire.requestFrom(MPU, 14, true) != 14) {
      delay(3);
      continue;
    }

    int16_t ax = lees16bit();
    int16_t ay = lees16bit();
    int16_t az = lees16bit();

    // Temperatuur overslaan
    lees16bit();

    // Gyroscoop overslaan
    lees16bit();
    lees16bit();
    lees16bit();

    somAx += ax;
    somAy += ay;
    somAz += az;

    geldig++;

    delay(3);
  }

  if (geldig == 0) {
    Serial.println("FOUT: geen MPU6050 gevonden!");
    return;
  }

  // Gemiddelde meetwaarden
  double gemiddeldeAx = somAx / geldig;
  double gemiddeldeAy = somAy / geldig;
  double gemiddeldeAz = somAz / geldig;

  // Accelerometer offsets berekenen
  int ax_offset = round(gemiddeldeAx);
  int ay_offset = round(gemiddeldeAy);
  int az_offset = round(gemiddeldeAz - zwaartekracht);

  // Resultaten tonen
  Serial.println();
  Serial.println("===== KALIBRATIE KLAAR =====");

  Serial.print("Gemiddelde AX: ");
  Serial.println(gemiddeldeAx, 2);

  Serial.print("Gemiddelde AY: ");
  Serial.println(gemiddeldeAy, 2);

  Serial.print("Gemiddelde AZ: ");
  Serial.println(gemiddeldeAz, 2);

  Serial.println();
  Serial.println("===== JULLIE OFFSETS =====");

  Serial.print("const int ax_offset = ");
  Serial.print(ax_offset);
  Serial.println(";");

  Serial.print("const int ay_offset = ");
  Serial.print(ay_offset);
  Serial.println(";");

  Serial.print("const int az_offset = ");
  Serial.print(az_offset);
  Serial.println(";");

  Serial.println("==========================");
}

void loop() {
}