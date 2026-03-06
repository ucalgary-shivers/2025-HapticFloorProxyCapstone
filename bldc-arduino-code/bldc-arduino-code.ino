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
#include <SimpleFOC.h>

//motor 1 pins
#define IN1_1 8
#define IN2_1 3
#define IN3_1 46
#define EN_1 9
#define SDA_1 47  //motor 1 encoder I2C
#define SCL_1 48

//motor 2 pins
#define IN1_2 15
#define IN2_2 16
#define IN3_2 17
#define EN_2 18
#define SDA_2 21  //motor 2 encoder I2C
#define SCL_2 45

//motor 3 pins 
#define IN1_3 1
#define IN2_3 2
#define IN3_3 42
#define EN_3 41
#define SDA_3 39  //motor 3 encoder I2C
#define SCL_3 40

//sensors
MagneticSensorI2C sensor1 = MagneticSensorI2C(0x36, 12, 0x0C, 8);
MagneticSensorI2C sensor2 = MagneticSensorI2C(0x36, 12, 0x0C, 8);
MagneticSensorI2C sensor3 = MagneticSensorI2C(0x36, 12, 0x0C, 8);

TwoWire I2Cbus1 = TwoWire(0);  //I2C bus for motor 1
TwoWire I2Cbus2 = TwoWire(1);  //I2C bus for motor 2
TwoWire I2Cbus3 = TwoWire(2);  //I2C bus for motor 3

//all 11 pole
BLDCMotor motor1 = BLDCMotor(11);
BLDCMotor motor2 = BLDCMotor(11);
BLDCMotor motor3 = BLDCMotor(11);

//drivers
BLDCDriver3PWM driver1 = BLDCDriver3PWM(IN1_1, IN2_1, IN3_1, EN_1);
BLDCDriver3PWM driver2 = BLDCDriver3PWM(IN1_2, IN2_2, IN3_2, EN_2);
BLDCDriver3PWM driver3 = BLDCDriver3PWM(IN1_3, IN2_3, IN3_3, EN_3);

float rampAngle = 3.14;      // 180 degrees in radians
float minTorque = 0.3;        // minimum torque for small angles
float maxTorque = 3.0;        // maximum torque (adjust as needed)

//track continuous angles
float continuousAngle1 = 0, continuousAngle2 = 0, continuousAngle3 = 0;
float prevAngle1 = 0, prevAngle2 = 0, prevAngle3 = 0;

void setup() {
  Serial.begin(115200);
  
  //initialize I2C bus
  Wire.begin();
  
  //initialize each I2C bus with its specific pins
  I2Cbus1.begin(SDA_1, SCL_1);  // Motor 1 encoder on pins 47/48
  I2Cbus2.begin(SDA_2, SCL_2);  // Motor 2 encoder on pins 21/45
  I2Cbus3.begin(SDA_3, SCL_3);  // Motor 3 encoder on pins 39/40
  
  //motor setup
  setupMotor(motor1, driver1, sensor1, I2Cbus1, continuousAngle1, prevAngle1);
  setupMotor(motor2, driver2, sensor2, I2Cbus2, continuousAngle2, prevAngle2);
  setupMotor(motor3, driver3, sensor3, I2Cbus3, continuousAngle3, prevAngle3);
  
}

void setupMotor(BLDCMotor &motor, BLDCDriver3PWM &driver, MagneticSensorI2C &sensor, TwoWire &i2cBus, float &contAngle, float &prev) {
  
  sensor.init(&i2cBus);
  motor.linkSensor(&sensor);
  
  driver.voltage_power_supply = 12;
  driver.init();
  motor.linkDriver(&driver);
  
  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motor.controller = MotionControlType::torque;
  motor.voltage_limit = 6;
  
  motor.PID_velocity.P = 0.05f;
  motor.PID_velocity.I = 0.02f;
  motor.PID_velocity.D = 0;
  motor.LPF_velocity.Tf = 0.01f;
  
  motor.useMonitoring(Serial);
  
  motor.current_sense = nullptr;
  motor.init();
  motor.initFOC();
  
  contAngle = sensor.getAngle();
  prev = contAngle;
}

float computeTorque(BLDCMotor &motor, MagneticSensorI2C &sensor, float &contAngle, float &prevAngle) {
    
  float rawAngle = sensor.getAngle();
  float delta = rawAngle - prevAngle;
  
  // Handle wrap-around
  if (delta > PI) delta -= 2 * PI;
  if (delta < -PI) delta += 2 * PI;
  
  contAngle += delta;
  prevAngle = rawAngle;
  
  float absAngle = fabs(contAngle);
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
  
  if (contAngle > 0) {
      //motor turned right
      return -magnitude;  //push back left
  } else {
      //motor turned left
      return magnitude;   //oush back right
  }
}

void loop() {
  motor1.loopFOC();
  motor2.loopFOC();
  motor3.loopFOC();
  
  //update and move motor1
  float torque1 = computeTorque(motor1, sensor1, continuousAngle1, prevAngle1);
  motor1.move(torque1);
  
  //update and move motor2
  float torque2 = computeTorque(motor2, sensor2, continuousAngle2, prevAngle2);
  motor2.move(torque2);
  
  //update and move motor3
  float torque3 = computeTorque(motor3, sensor3, continuousAngle3, prevAngle3);
  motor3.move(torque3);
  
  //print status every 500ms
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint > 500) {
    Serial.print("M1: "); Serial.print(continuousAngle1);
    Serial.print(" | M2: "); Serial.print(continuousAngle2);
    Serial.print(" | M3: "); Serial.println(continuousAngle3);
    lastPrint = millis();
  }
}
