#include <Arduino.h>
#include <SimpleFOC.h>

//mux i2c address
#define MUX_ADDR 0x70

//channel assignments for each motor on the mux
#define MOTOR1_CHANNEL 0
#define MOTOR2_CHANNEL 1
#define MOTOR3_CHANNEL 2

//motor 1 pins
#define IN1_1 8
#define IN2_1 3
#define IN3_1 46
#define EN_1 9

//motor 2 pins
#define IN1_2 15
#define IN2_2 16
#define IN3_2 17
#define EN_2 18

//motor 3 pins 
#define IN1_3 4
#define IN2_3 5
#define IN3_3 6
#define EN_3 7

//sensors
MagneticSensorI2C sensor1 = MagneticSensorI2C(AS5600_I2C);
MagneticSensorI2C sensor2 = MagneticSensorI2C(AS5600_I2C);
MagneticSensorI2C sensor3 = MagneticSensorI2C(AS5600_I2C);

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
const float DEAD_ZONE = 0.03f; //deadzone size

//track continuous angles
float continuousAngle1 = 0, continuousAngle2 = 0, continuousAngle3 = 0;
float prevAngle1 = 0, prevAngle2 = 0, prevAngle3 = 0;
float center_angle1 = 0, center_angle2 = 0, center_angle3 = 0;

//function to select which mux channel is active
void selectMuxChannel(uint8_t channel) {

  Wire.beginTransmission(MUX_ADDR);
  Wire.write(1 << channel);  //send byte to select channel (0x01 for ch0, 0x02 for ch1, etc)
  Wire.endTransmission();
}

void setup() {
  Serial.begin(115200);
  
  //initialize main i2c bus (ESP32 to MUX)
  //using ESP32 default i2c pins 47/48
  Wire.begin();

  //select motor 1's channel before initializing its sensor
  selectMuxChannel(MOTOR1_CHANNEL);
  setupMotor(motor1, driver1, sensor1, continuousAngle1, prevAngle1, center_angle1);
  
  //motor setup
  selectMuxChannel(MOTOR2_CHANNEL);
  setupMotor(motor2, driver2, sensor2, continuousAngle2, prevAngle2, center_angle2);

  selectMuxChannel(MOTOR3_CHANNEL);
  setupMotor(motor3, driver3, sensor3, continuousAngle3, prevAngle3, center_angle3);
}

void setupMotor(BLDCMotor &motor, BLDCDriver3PWM &driver, MagneticSensorI2C &sensor, float &contAngle, float &prev, float &center) {
  
  //new: sensor init now uses the currently selected mux channel
  sensor.init();  //removed the &i2cBus parameter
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
  
  delay(500);
  center = motor.shaft_angle;
  contAngle = center;
  prev = center;
}

float computeTorque(float &contAngle, float &prevAngle, MagneticSensorI2C &sensor, float center) {
    
  float rawAngle = sensor.getAngle();
  float delta = rawAngle - prevAngle;
  
  // Handle wrap-around
  if (delta > PI) delta -= 2 * PI;
  if (delta < -PI) delta += 2 * PI;
  
  contAngle += delta;
  prevAngle = rawAngle;
  //position relative to calibrated center
  float position_error = contAngle - center;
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

    //if magnitude < minTorque, stay at 0.3 
  if (magnitude < minTorque) magnitude = minTorque;

  float torque;
  if (position_error > 0) {
    torque = -magnitude;
  } else {
    torque = magnitude;
  }
  //deadzone
  if (fabs(position_error) < DEAD_ZONE) {
    torque = 0;
  }
  //min torque outside deadzone
  else if (fabs(torque) < minTorque) {
    if (position_error > 0) {
      torque = -minTorque;
    } else {
      torque = minTorque;
    }
  }
  return torque;
}

void loop() {
  //select motor 1's channel before reading its sensor
  selectMuxChannel(MOTOR1_CHANNEL);
  motor1.loopFOC();

  selectMuxChannel(MOTOR2_CHANNEL);
  motor2.loopFOC();

  selectMuxChannel(MOTOR3_CHANNEL);
  motor3.loopFOC();
  
  //update motor 1 
  selectMuxChannel(MOTOR1_CHANNEL);
  float torque1 = computeTorque(continuousAngle1, prevAngle1, sensor1, center_angle1);
  motor1.move(torque1);
  
  //update motor 2 
  selectMuxChannel(MOTOR2_CHANNEL);
  float torque2 = computeTorque(continuousAngle2, prevAngle2, sensor2, center_angle2);
  motor2.move(torque2);
  
  //update motor 3 
  selectMuxChannel(MOTOR3_CHANNEL);
  float torque3 = computeTorque(continuousAngle3, prevAngle3, sensor3, center_angle3);
  motor3.move(torque3);

  //print status every 500ms
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint > 500) {
    Serial.print("M1: "); Serial.print(torque1);
    Serial.print(" M2: "); Serial.print(torque2);
    Serial.print(" M3: "); Serial.println(torque3);
    Serial.println();
    lastPrint = millis();

  }
}