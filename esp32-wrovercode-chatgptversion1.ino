#include <Wire.h>
#include <PID_v1.h>
#include <math.h>

// Accelerometer offsets
const int ax_offset = -791;
const int ay_offset = -5;
const int az_offset = -1391;

// Gyro offset
const int gx_offset = -318;

// Correcties
const float roll_offset = -8.23;
const float hoekOffset = -1.00;

// PID variabelen
double input, output, setpoint;

double Kp = 100;
double Ki = 0;
double Kd = 0;

PID myPID(&input, &output, &setpoint,
          Kp, Ki, Kd, DIRECT);

// MPU6050
int16_t ax, ay, az;

// Complementary filter
float hoek = 0;
unsigned long vorigeTijd = 0;
const int interval = 10;

// I2C pinnen ESP32
const int SDA_PIN = 21;
const int SCL_PIN = 22;

// Motorpinnen ESP32
const int IN1 = 25;
const int IN2 = 26;
const int IN3 = 27;
const int IN4 = 14;

const int ENA = 32;
const int ENB = 33;

void setup()
{
  Serial.begin(115200);

  // MPU6050 communicatie
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);

  // MPU6050 wakker maken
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

  // PID configuratie
  setpoint = 0;
  myPID.SetOutputLimits(-255, 255);
  myPID.SetSampleTime(10);
  myPID.SetMode(AUTOMATIC);
}

void loop()
{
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

      

      // PID berekening
      input = hoek - hoekOffset;
      myPID.Compute();

      int motorPower = (int)fabs(output);
motorPower = constrain(motorPower, 0, 255);

static unsigned long laatstePrint = 0;

if (millis() - laatstePrint >= 100) {
  Serial.print("Hoek: ");
  Serial.print(hoek);

  Serial.print(" | Input: ");
  Serial.print(input);

  Serial.print(" | Output: ");
  Serial.print(output);

  Serial.print(" | Motorvermogen: ");
  Serial.println(motorPower);

  laatstePrint = millis();
}

      

      // Minimale motordrempel
      if (motorPower > 0 && motorPower < 15)
      {
        motorPower = 15;
      }

      if (output > 0)
      {
        vooruit(motorPower);
      }
      else if (output < 0)
      {
        achteruit(motorPower);
      }
      else
      {
        stopMotoren();
      }

      // Tijdelijk handig voor testen
      Serial.println(hoek);
    }
  }
}

void vooruit(int snelheid)
{
  analogWrite(ENA, snelheid);
  analogWrite(ENB, snelheid);

  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
}

void achteruit(int snelheid)
{
  analogWrite(ENA, snelheid);
  analogWrite(ENB, snelheid);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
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
