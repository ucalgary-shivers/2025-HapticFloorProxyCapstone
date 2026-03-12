#include <Arduino.h>
#include <SimpleFOC.h> // Be sure to load this library

#define BOOT_BUTTON 0

// PIN CONFIG
#define IN1 8
#define IN2 3
#define IN3 46
#define EN 9

int mode = 0; // 0 = spring mode, 1 = oscillation mode
bool lastButtonState = HIGH;

float startAngle = 0;
float targetAngle = 0;
bool goingForward = true;

MagneticSensorI2C sensor = MagneticSensorI2C(AS5600_I2C); // Using I2C communication, connect the SDA and SCL pins of AS5600 to the corresponding SDA and SCL pins of ESP32. There is no need to define the pins. If you want to use other pins, you can do so, but you need to redefine them.

// BLDC motor & driver instance
BLDCMotor motor = BLDCMotor(11);                           // The number of pole pairs of 2804 and 2208 motors is 7, and the number of pole pairs of 4015 motors is 11
BLDCDriver3PWM driver = BLDCDriver3PWM(IN1, IN2, IN3, EN); // PWM pins are 8, 3, and 46, and the enable pin is 9. The wiring of the FOC board and the development board must correspond.

float rampAngle = 3.14; // 180 degrees in radians
float minTorque = 0.3;  // minimum torque for small angles
float maxTorque = 7.5;
const float DEAD_ZONE = 0.03f;

// track continuous angle
float continuousAngle = 0;
float prevAngle = 0;
float center_angle = 0;

// oscillation mode states
enum OscState
{
  MOVING_FORWARD,
  PAUSE_FORWARD,
  RETURN_TO_CENTER
};

OscState oscState = MOVING_FORWARD;

unsigned long pauseStart = 0;
const int pauseTime = 200; // milliseconds

void setup()
{ // Initialization

  pinMode(BOOT_BUTTON, INPUT_PULLUP);
  Serial.begin(115200);
  sensor.init();             // Sensor initialization
  motor.linkSensor(&sensor); // Motor to sensor connection

  // Driver configuration
  driver.voltage_power_supply = 12; // Power supply voltage connected to the driver
  driver.init();                    // Driver initialization
  motor.linkDriver(&driver);        // Connect the motor to the driver

  // Choose FOC modulation (optional)
  motor.foc_modulation = FOCModulationType::SpaceVectorPWM; // Use PWM drive
  motor.controller = MotionControlType::torque;             // Torque mode
  motor.voltage_limit = 11.5;                               // Limit the maximum voltage. This value is generally half the supply voltage.

  // Velocity PI controller parameters
  motor.PID_velocity.P = 0.05f; // Velocity P value. This value should not be too large, otherwise it will cause jitter.
  motor.PID_velocity.I = 0.02;  // A larger value will slow down the response.
  motor.PID_velocity.D = 0;
  motor.LPF_velocity.Tf = 0.01f; // filtering

  motor.useMonitoring(Serial); // Use monitoring with serial

  motor.init();    // Initialize the motor
  motor.initFOC(); // Align sensor and start FOC

  motor.P_angle.P = 40;
  motor.velocity_limit = 2;

  // calibrate the center
  delay(500);                       // give it a moment to settle
  center_angle = motor.shaft_angle; // store current position as center
  continuousAngle = center_angle;   // reset continuous angle
  prevAngle = center_angle;

  startAngle = center_angle;
  targetAngle = center_angle + PI;

  Serial.println(F("Motor ready."));
  delay(1000);
}

void loop()
{
  bool buttonState = digitalRead(BOOT_BUTTON);

  if (buttonState == LOW && lastButtonState == HIGH)
  {

    mode = !mode;

    Serial.print("Mode changed to: ");
    Serial.println(mode);

    if (mode == 0)
    {
      motor.controller = MotionControlType::torque;
    }

    startAngle = continuousAngle;
    targetAngle = startAngle + PI;
    oscState = MOVING_FORWARD;

    delay(200);
  }

  lastButtonState = buttonState;
  motor.loopFOC();

  float rawAngle = motor.shaft_angle;
  float delta = rawAngle - prevAngle;

  if (delta > PI)
    delta -= 2 * PI;
  if (delta < -PI)
    delta += 2 * PI;

  continuousAngle += delta;
  prevAngle = rawAngle;

  if (mode == 0)
  {

    // SPRING MODE

    float position_error = continuousAngle - center_angle;
    float absAngle = fabs(position_error);

    float magnitude;

    if (absAngle <= rampAngle)
    {
      float ratio = absAngle / rampAngle;
      magnitude = maxTorque * ratio;
    }
    else
    {
      magnitude = maxTorque;
    }

    float torque;

    if (position_error > 0)
      torque = -magnitude;
    else
      torque = magnitude;

    if (fabs(position_error) < DEAD_ZONE)
    {
      torque = 0;
    }
    else if (fabs(torque) < minTorque)
    {
      if (position_error > 0)
        torque = -minTorque;
      else
        torque = minTorque;
    }

    motor.move(torque);
  }
  else
  {
    // OSCILLATION MODE

    float travelTorque = 3.8;
    float holdTorque = 3.5;

    float error = targetAngle - continuousAngle;

    // normalize
    while (error > PI)
      error -= 2 * PI;
    while (error < -PI)
      error += 2 * PI;

    float torque = 0;

    switch (oscState)
    {

    case MOVING_FORWARD:

      torque = travelTorque;

      if (fabs(error) < 0.05)
      {
        oscState = PAUSE_FORWARD;
        pauseStart = millis();
      }

      break;

    case PAUSE_FORWARD:

      torque = holdTorque;

      if (millis() - pauseStart > pauseTime)
      {
        targetAngle = startAngle; // go back to center
        oscState = RETURN_TO_CENTER;
      }

      break;

    case RETURN_TO_CENTER:

      torque = -travelTorque;

      if (fabs(error) < 0.05)
      {
        pauseStart = millis();
        oscState = MOVING_FORWARD;
        targetAngle = startAngle + PI; // push forward again
      }

      break;
    }

    // damping
    torque -= motor.shaft_velocity * 0.25;
    motor.move(torque);
  }
}
