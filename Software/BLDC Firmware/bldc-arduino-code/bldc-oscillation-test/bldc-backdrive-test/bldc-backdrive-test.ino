#include <Arduino.h>
#include <SimpleFOC.h>

//mux i2c address
#define MUX_ADDR 0x70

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

//all 11 pole
BLDCMotor motor1 = BLDCMotor(11);

//drivers
BLDCDriver3PWM driver1 = BLDCDriver3PWM(IN1_1, IN2_1, IN3_1, EN_1);

float rampAngle = 1.57;      // 90 degrees in radians
float minTorque = 0.3;        // minimum torque for small angles
float maxTorque = 3.5;        // maximum torque 
const float DEAD_ZONE = 0.03f; //deadzone size

//mode selection
enum HapticMode { SPRING, OSCILLATION, WAVE };
HapticMode currentMode = SPRING;  //start in spring mode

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

//serial command parser
void handleSerialCommands() {
  if (Serial.available() > 0) {
    String command = Serial.readStringUntil('\n');
    command.trim();
    
    if (command.startsWith("MODE")) {
      int mode = command.substring(5).toInt();
      if (mode == 0) {
        currentMode = SPRING;
        //recenter continuous angles when switching to spring
        continuousAngle1 = center_angle1;
        prevAngle1 = center_angle1;
        Serial.println("Switched to SPRING mode");
      } else {
        Serial.println("Invalid mode. Use MODE 0 (spring), 1 (oscillation), or 2 (wave)");
      }
    }
    else {
      Serial.println("Unknown command. Use MODE 0, 1, or 2");
    }
  }
}

void setup() {
  Serial.begin(115200);
  
  //initialize main i2c bus (ESP32 to MUX)
  Wire.begin();

  //select motor 1's channel before initializing its sensor
  setupMotor(motor1, driver1, sensor1, continuousAngle1, prevAngle1, center_angle1);

  static unsigned long startTime = millis();
  Serial.println("System Ready. Commands: MODE 0 (spring)");
}

void setupMotor(BLDCMotor &motor, BLDCDriver3PWM &driver, MagneticSensorI2C &sensor, float &contAngle, float &prev, float &center) {
  
  sensor.init();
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
  
  if (delta > PI) delta -= 2 * PI;
  if (delta < -PI) delta += 2 * PI;
  
  contAngle += delta;
  prevAngle = rawAngle;
  
  float position_error = contAngle - center;
  float absAngle = fabs(position_error);

  float magnitude;
  if (absAngle <= rampAngle) {
    float ratio = absAngle / rampAngle;
    magnitude = maxTorque * ratio;
  } else {
    magnitude = maxTorque;
  }

  magnitude = maxTorque;

  if (magnitude < minTorque) magnitude = minTorque;

  float torque;
  if (position_error > 0) {
    torque = -magnitude;
  } else {
    torque = magnitude;
  }
  
  if (fabs(position_error) < DEAD_ZONE) {
    torque = 0;
  }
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
  motor1.loopFOC();
  
  float torque1;
  
  if (currentMode == SPRING) {
    //spring mode
    torque1 = computeTorque(continuousAngle1, prevAngle1, sensor1, center_angle1);
  }

  //apply torque to motor
  motor1.move(torque1);
  
  //handle serial commands
  handleSerialCommands();

  //debug
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint > 1000) {
    Serial.print("Mode: ");
    if (currentMode == SPRING) Serial.print("SPRING");
    Serial.print(" | M1: "); Serial.print(torque1);
    lastPrint = millis();
  }
}