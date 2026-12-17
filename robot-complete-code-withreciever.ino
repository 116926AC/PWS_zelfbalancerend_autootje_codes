#include <Wire.h>
#include <PID_v1.h>
#include <math.h>
#include <IRremote.hpp>

// IR ontvanger
const int IR_PIN = 23;

// IR codes
const uint32_t KNOP_OMHOOG = 0xB946FF00;
const uint32_t KNOP_OMLAAG = 0xEA15FF00;
const uint32_t KNOP_LINKS  = 0xBB44FF00;
const uint32_t KNOP_RECHTS = 0xBC43FF00;
const uint32_t KNOP_OK     = 0xBF40FF00;

// Rijopdrachten
int rijrichting = 0;
int draairichting = 0;

const float correctieLinks = 1.00;
const float correctieRechts = 1.085;

unsigned long laatsteIR = 0;
const unsigned long IR_TIMEOUT = 250;

// Accelerometer offsets
const int ax_offset = -791;
const int ay_offset = -5;
const int az_offset = -1391;

// Gyro offset
const int gx_offset = -318;

// Correcties
const float roll_offset = 0;
const float hoekOffset = -2.00;

// PID variabelen
double input, output, setpoint;

double Kp = 30;
double Ki = 350;
double Kd = 1;



PID myPID(&input, &output, &setpoint,
          Kp, Ki, Kd, DIRECT);

// MPU6050
int16_t ax, ay, az;

// Complementary filter
float hoek = 0;
unsigned long vorigeTijd = 0;
const int interval = 10;

// I2C pinnen
const int SDA_PIN = 21;
const int SCL_PIN = 22;

// Motorpinnen
const int IN1 = 25;
const int IN2 = 26;
const int IN3 = 27;
const int IN4 = 14;

const int ENA = 32;
const int ENB = 33;

// Instellingen afstandsbediening
const double RIJ_HOEK = 2.0;
const int DRAAI_VERMOGEN = 30;

void setup()
{
  Serial.begin(115200);

  // IR ontvanger
  IrReceiver.begin(IR_PIN, ENABLE_LED_FEEDBACK);

  // MPU6050
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);

  Wire.beginTransmission(0x68);
  Wire.write(0x6B);
  Wire.write(0);
  Wire.endTransmission(true);

  // Motorpinnen
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  stopMotoren();

  // PID
  setpoint = 0;
  myPID.SetOutputLimits(-255, 255);
  myPID.SetSampleTime(10);
  myPID.SetMode(AUTOMATIC);
}

void leesAfstandsbediening()
{
  if (IrReceiver.decode())
  {
    uint32_t code =
      IrReceiver.decodedIRData.decodedRawData;

    if (code == 0)
    {
      // Herhaalsignaal: opdracht actief houden
      if (rijrichting != 0 || draairichting != 0)
        laatsteIR = millis();
    }
    else
    {
      if (code == KNOP_OMHOOG)
      {
        rijrichting = 1.7;
        draairichting = 0;
        laatsteIR = millis();
      }
      else if (code == KNOP_OMLAAG)
      {
        rijrichting = -1;
        draairichting = 0;
        laatsteIR = millis();
      }
      else if (code == KNOP_LINKS)
      {
        rijrichting = 0;
        draairichting = -1;
        laatsteIR = millis();
      }
      else if (code == KNOP_RECHTS)
      {
        rijrichting = 0;
        draairichting = 1;
        laatsteIR = millis();
      }
      else if (code == KNOP_OK)
      {
        rijrichting = 0;
        draairichting = 0;
        laatsteIR = millis();
      }
    }

    IrReceiver.resume();
  }

  // Automatisch terug naar neutraal
  if (millis() - laatsteIR > IR_TIMEOUT)
  {
    rijrichting = 0;
    draairichting = 0;
  }
}

void loop()
{
  leesAfstandsbediening();

  unsigned long huidigeTijd = millis();

  if (huidigeTijd - vorigeTijd >= interval)
  {
    float dt = (huidigeTijd - vorigeTijd) / 1000.0;
    vorigeTijd = huidigeTijd;

    Wire.beginTransmission(0x68);
    Wire.write(0x3B);
    Wire.endTransmission(false);
    Wire.requestFrom(0x68, 14, true);

    if (Wire.available() >= 14)
    {
      ax = Wire.read() << 8 | Wire.read();
      ay = Wire.read() << 8 | Wire.read();
      az = Wire.read() << 8 | Wire.read();

      Wire.read();
      Wire.read();

      int16_t gx = Wire.read() << 8 | Wire.read();

      Wire.read();
      Wire.read();
      Wire.read();
      Wire.read();

      // Offsetcorrectie
      ax -= ax_offset;
      ay -= ay_offset;
      az -= az_offset;
      gx -= gx_offset;

      // Accelerometerhoek
      float accRoll =
        atan2(ay, sqrt((long)ax * ax +
                       (long)az * az)) * 180.0 / PI;

      accRoll -= roll_offset;

      // Gyroscoop
      float gyroSnelheid = gx / 131.0;

      // Complementary filter
      hoek = 0.98 * (hoek + gyroSnelheid * dt)
             + 0.02 * accRoll;

      // Gewenste balanshoek aanpassen
      setpoint = rijrichting * RIJ_HOEK;

      // PID berekening
      input = hoek - hoekOffset;
      myPID.Compute();

      // Basisvermogen voor balans
      int motorLinks = (int)output;
      int motorRechts = (int)output;

      // Draaien door verschil in motorsnelheid
      motorLinks -= draairichting * DRAAI_VERMOGEN;
      motorRechts += draairichting * DRAAI_VERMOGEN;

      motorLinks = constrain(motorLinks, -255, 255);
      motorRechts = constrain(motorRechts, -255, 255);

      // Motoren aansturen
      motor1(motorLinks);
      motor2(motorRechts);

      // Debug
      static unsigned long laatstePrint = 0;

      if (millis() - laatstePrint >= 100)
      {
        Serial.print("Hoek: ");
        Serial.print(hoek);

        Serial.print(" | Input: ");
        Serial.print(input);

        Serial.print(" | Output: ");
        Serial.print(output);

        Serial.print(" | Rijrichting: ");
        Serial.print(rijrichting);

        Serial.print(" | Draaien: ");
        Serial.println(draairichting);

        laatstePrint = millis();
      }
    }
  }
}

// Motor 1: positieve waarde = vooruit
void motor1(int snelheid)
{
    snelheid = constrain(snelheid * correctieLinks, -255, 255);

  if (snelheid > 0)
  {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
  }
  else if (snelheid < 0)
  {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
  }
  else
  {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
  }

  analogWrite(ENA, abs(snelheid));
}

// Motor 2: positieve waarde = vooruit
void motor2(int snelheid)
{
   snelheid = constrain(snelheid * correctieRechts, -255, 255);

  if (snelheid > 0)
  {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
  }
  else if (snelheid < 0)
  {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
  }
  else
  {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
  }

  analogWrite(ENB, abs(snelheid));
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