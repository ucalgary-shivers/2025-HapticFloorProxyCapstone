#include <Arduino.h>
#include <SimpleFOC.h> // Be sure to load this library

// PIN CONFIG
#define IN1 8
#define IN2 3
#define IN3 46
#define EN 9

MagneticSensorI2C sensor = MagneticSensorI2C(AS5600_I2C); // Using I2C communication, connect the SDA and SCL pins of AS5600 to the corresponding SDA and SCL pins of ESP32. There is no need to define the pins. If you want to use other pins, you can do so, but you need to redefine them.

// BLDC motor & driver instance
BLDCMotor motor = BLDCMotor(11); // The number of pole pairs of 2804 and 2208 motors is 7, and the number of pole pairs of 4015 motors is 11
BLDCDriver3PWM driver = BLDCDriver3PWM(IN1, IN2, IN3, EN); //PWM pins are 8, 3, and 46, and the enable pin is 9. The wiring of the FOC board and the development board must correspond.

float rampAngle = 3.14;      //180 degrees in radians 
float minTorque = 0.3;      //minimum torque for small angles
float maxTorque = 4.0;
const float DEAD_ZONE = 0.03f;

//track continuous angle
float continuousAngle = 0;
float prevAngle = 0;
float center_angle = 0; 

void setup() { //Initialization
  Serial.begin(115200);
  sensor.init(); //Sensor initialization
  motor.linkSensor(&sensor); //Motor to sensor connection

  // Driver configuration
  driver.voltage_power_supply = 12; //Power supply voltage connected to the driver
  driver.init(); //Driver initialization
  motor.linkDriver(&driver); // Connect the motor to the driver

  // Choose FOC modulation (optional)
  motor.foc_modulation = FOCModulationType::SpaceVectorPWM; // Use PWM drive
  motor.controller = MotionControlType::torque; // Torque mode
  motor.voltage_limit = 6; // Limit the maximum voltage. This value is generally half the supply voltage.

  // Velocity PI controller parameters
  motor.PID_velocity.P = 0.05f; // Velocity P value. This value should not be too large, otherwise it will cause jitter.
  motor.PID_velocity.I = 0.02; // A larger value will slow down the response.
  motor.PID_velocity.D = 0;
  motor.LPF_velocity.Tf = 0.01f; //filtering

  motor.useMonitoring(Serial); // Use monitoring with serial

  motor.init(); // Initialize the motor
  motor.initFOC(); // Align sensor and start FOC

  //calibrate the center
  _delay(500);  //give it a moment to settle
  center_angle = motor.shaft_angle;  //store current position as center
  continuousAngle = center_angle;     //reset continuous angle
  prevAngle = center_angle;

  Serial.println(F("Motor ready."));
  _delay(1000);
}

void loop() {
  motor.loopFOC();
  
  float rawAngle = sensor.getAngle(); //get raw angle
  float delta = rawAngle - prevAngle; //tracks how much we've moved
  
  //handle wrap-around (if delta > PI, we wrapped the other way)
  if (delta > PI) delta -= 2 * PI;
  if (delta < -PI) delta += 2 * PI;
  
  continuousAngle += delta;
  prevAngle = rawAngle;
  //use position relative to calibrated center
  float position_error = continuousAngle - center_angle;
  float absAngle = fabs(position_error);
  float magnitude;
  if (absAngle <= rampAngle) {
      //within 0 - rampAngle: torque increases with angle
      float ratio = absAngle / rampAngle;
      magnitude = maxTorque * ratio;
  } else {
      //past rampAngle: holds max torque forever
      magnitude = maxTorque;
  }

  //apply torque in correct direction
  float torque;
  if (position_error > 0) {
    //turned to the right
    torque = -magnitude;  //push back to the left
  } else {
    //turned to left or at centre
    torque = magnitude;    //push back to the right
  }

  //deadzone so there's no buzzing in the center
  if (fabs(position_error) < DEAD_ZONE) {
    torque = 0;
  } 
  // only apply minTorque  if we're outside the deadzone and magnitude is too small
  else if (fabs(torque) < minTorque){
    if (position_error > 0) {
    torque = -minTorque;  // turned right, push back left
    } else {
      torque = minTorque;    // turned left, push back right
    }
  }
  
  motor.move(torque);
  
  //debug
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint > 300) {
      Serial.print("Angle: ");
      Serial.print(rawAngle);
      Serial.print(" | Torque: ");
      Serial.println(torque);
      lastPrint = millis();
  }
}