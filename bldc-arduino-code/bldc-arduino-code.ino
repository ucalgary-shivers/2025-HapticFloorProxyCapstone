// #include <Arduino.h>

// /*
//   AnalogReadSerial

//   Reads an analog input on pin 0, prints the result to the Serial Monitor.
//   Graphical representation is available using Serial Plotter (Tools > Serial Plotter menu).
//   Attach the center pin of a potentiometer to pin A0, and the outside pins to +5V and ground.

//   This example code is in the public domain.

//   https://docs.arduino.cc/built-in-examples/basics/AnalogReadSerial/
// */

// // the setup routine runs once when you press reset:
// void setup() {
//   // initialize serial communication at 9600 bits per second:
//   Serial.begin(9600);
// }

// // the loop routine runs over and over again forever:
// void loop() {
//   // read the input on analog pin 0:
//   int sensorValue = analogRead(A0);
//   // print out the value you read:
//   Serial.println(sensorValue);
//   delay(1);  // delay in between reads for stability
// }

#include <Arduino.h>

/**
*
* Position/angle motion control example
* Steps:
* 1) Configure the motor and magnetic sensor
* 2) Run the code
* 3) Set the target angle (in radians) from serial terminal
*
*/
#include <SimpleFOC.h> // Be sure to load this library

MagneticSensorI2C sensor = MagneticSensorI2C(AS5600_I2C); // Using I2C communication, connect the SDA and SCL pins of AS5600 to the corresponding SDA and SCL pins of ESP32. There is no need to define the pins. If you want to use other pins, you can do so, but you need to redefine them.

// BLDC motor & driver instance
BLDCMotor motor = BLDCMotor(11); // The number of pole pairs of 2804 and 2208 motors is 7, and the number of pole pairs of 4015 motors is 11
BLDCDriver3PWM driver = BLDCDriver3PWM(8,3,46,9); //PWM pins are 8, 3, and 46, and the enable pin is 9. The wiring of the FOC board and the development board must correspond.

float rampAngle = 3.14;      //180 degrees in radians 
float minTorque = 0.3;      //minimum torque for small angles
float maxTorque = 4.0;

// Track continuous angle (no wrapping!)
float continuousAngle = 0;
float prevAngle = 0;

void setup() { //Initialization
Serial.begin(115200);
// Initialize magnetic sensor hardware
sensor.init(); //Sensor initialization
// Link the motor to the sensor
motor.linkSensor(&sensor); //Motor to sensor connection

// Driver configuration
// Power supply voltage [V]
driver.voltage_power_supply = 12; //Power supply voltage connected to the driver
driver.init(); //Driver initialization
// Link the motor and the driver
motor.linkDriver(&driver); // Connect the motor to the driver

// Choose FOC modulation (optional)
motor.foc_modulation = FOCModulationType::SpaceVectorPWM; // Use PWM drive

// Set the motion control loop to be used
motor.controller = MotionControlType::torque; // torque mode

// Velocity PI controller parameters
motor.PID_velocity.P = 0.05f; // Velocity P value. This value should not be too large, otherwise it will cause jitter.
motor.PID_velocity.I = 0.02; // A larger value will slow down the response.
motor.PID_velocity.D = 0;
// Maximum voltage to be set to the motor
motor.voltage_limit = 6; // Limit the maximum voltage. This value is generally half the supply voltage.

// Velocity low-pass filtering time constant
// The lower the less filtered value
motor.LPF_velocity.Tf = 0.01f; // Filtering

// Angle P controller
motor.P_angle.P = 20; // P value for position PID control
// Maximum velocity of the position control
motor.velocity_limit = 15; // Maximum velocity limit, radians/second

// Use monitoring with serial
Serial.begin(115200); // Open the serial port
// Comment out if not needed
motor.useMonitoring(Serial); //

// Initialize motor
motor.init(); // Initialize the motor
// Align sensor and start FOC
motor.initFOC(); // Align sensor and start FOC

continuousAngle = sensor.getAngle();
prevAngle = continuousAngle;

Serial.println(F("Motor ready."));
_delay(1000);
}

void loop() {
motor.loopFOC(); // Start, apply power

//get raw angle
float rawAngle = sensor.getAngle();

//tracks how much we've moved
float delta = rawAngle - prevAngle;

// Handle wrap-around (if delta > PI, we wrapped the other way)
if (delta > PI) delta -= 2 * PI;
if (delta < -PI) delta += 2 * PI;

continuousAngle += delta;
prevAngle = rawAngle;

// Use continuous angle for calculations
float absAngle = fabs(continuousAngle);
float torque = 0; //initialize

// Calculate torque magnitude
float magnitude;

if (absAngle <= rampAngle) {
    //within 0 - rampAngle: torque increases with angle
    float ratio = absAngle / rampAngle;
    magnitude = maxTorque * ratio;
} else {
    //past rampAngle: holds max torque forever
    magnitude = maxTorque;
}

//if magnitude < minTorque, stay at 0.3 
if (magnitude < minTorque) magnitude = minTorque;

//apply torque in correct direction
if (continuousAngle > 0) {
  //turned to the right
  torque = -magnitude;  //push back to the left
} else {
  //turned to left or at centre
  torque = magnitude;    //push back to the right
}

motor.move(torque); // Move to target position

// Debug
static unsigned long lastPrint = 0;
if (millis() - lastPrint > 300) {
    Serial.print("Angle: ");
    Serial.print(rawAngle);
    Serial.print(" | Torque: ");
    Serial.println(torque);
    lastPrint = millis();
}

}