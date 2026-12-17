#include <Wire.h>

// Accelerometer offsets
const int ax_offset = -180;
const int ay_offset = 2021;
const int az_offset = 955;

// Gyro offsets
const int gx_offset = -399;

// Hoekcorrectie
const float roll_offset = 0.6;
const float hoekOffset = 0.6;

// MPU6050 waarden
int16_t ax, ay, az;

// Complementary filter
float hoek = 0;
unsigned long vorigeTijd;

// Motorpinnen
const int ENA = 5;
const int ENB = 6;

const int IN1 = 8;
const int IN2 = 9;

const int IN3 = 10;
const int IN4 = 11;

// Instellingen

const float Kp = 100;
const float Kd = 1;
float vorigeHoek = 0;

void setup()
{
  Serial.begin(9600);
  Wire.begin();

  // MPU6050 wakker maken
  Wire.beginTransmission(0x68);
  Wire.write(0x6B);
  Wire.write(0);
  Wire.endTransmission(true);

  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  stopMotoren();

  vorigeTijd = millis();

  
}

void loop()
{
  Wire.beginTransmission(0x68);
  Wire.write(0x3B);
  Wire.endTransmission(false);

  Wire.requestFrom(0x68, 14, true);

  if (Wire.available() >= 14)
  {
    // Accelerometer
    ax = Wire.read() << 8 | Wire.read();
    ay = Wire.read() << 8 | Wire.read();
    az = Wire.read() << 8 | Wire.read();

    // Temperatuur overslaan
    Wire.read();
    Wire.read();

    // Gyro
    int16_t gx = Wire.read() << 8 | Wire.read();

    // gy en gz overslaan
    Wire.read();
    Wire.read();
    Wire.read();
    Wire.read();

    // Accelerometer kalibratie
    ax -= ax_offset;
    ay -= ay_offset;
    az -= az_offset;

    // Gyro kalibratie
    gx -= gx_offset;

    // Roll berekenen
    float accRoll =
      atan2(ay, sqrt((long)ax * ax + (long)az * az))
      * 180.0 / PI;

    accRoll -= roll_offset;

    // Tijd tussen metingen
    unsigned long huidigeTijd = millis();

    float dt =
      (huidigeTijd - vorigeTijd) / 1000.0;

    vorigeTijd = huidigeTijd;

    // Gyro omzetten naar graden/s
    float gyroSnelheid = gx / 131.0;

    // Complementary filter
    hoek =
      0.995 * (hoek + gyroSnelheid * dt)
      + 0.005 * accRoll;

    // Nulpuntcorrectie
    float balansHoek = hoek - hoekOffset;

    

    // Simpele P-regelaar
    float fout = balansHoek;

    float afgeleide = (balansHoek - vorigeHoek);

    float pid =
          Kp * fout
        + Kd * afgeleide;

    vorigeHoek = balansHoek;

    int motorPower = abs(pid);

motorPower = constrain(motorPower, 0, 255);
if (motorPower > 0 && motorPower < 100)
{
    motorPower = 80;
}

// Dode zone rond het evenwicht
    if (abs(balansHoek) < 0.2)
    {
      stopMotoren();
    }
    else
    {
      // PID bepaalt de richting
      if (pid > 0)
      {
        achteruit(motorPower);
      }
      else
      {
        vooruit(motorPower);
      }
    }
      }
  }

void vooruit(int snelheid)
{
  analogWrite(ENA, snelheid);
  analogWrite(ENB, snelheid);

  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
}

void achteruit(int snelheid)
{
  analogWrite(ENA, snelheid);
  analogWrite(ENB, snelheid);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
}

void stopMotoren()
{
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}