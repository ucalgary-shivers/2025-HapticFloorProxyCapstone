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

float rampAngle = 1.57;      // 90 degrees in radians
float minTorque = 0.3;        // minimum torque for small angles
float maxTorque = 3.5;        // maximum torque 
const float DEAD_ZONE = 0.03f; //deadzone size

//oscillation mode parameters
float oscFrequency = 0.5;     // 0.5 Hz
unsigned long startTime = 0;   // timing for oscillation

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
        continuousAngle2 = center_angle2;
        continuousAngle3 = center_angle3;
        prevAngle1 = center_angle1;
        prevAngle2 = center_angle2;
        prevAngle3 = center_angle3;
        Serial.println("Switched to SPRING mode");
      } else if (mode == 1) {
        currentMode = OSCILLATION;
        startTime = millis();
        Serial.println("Switched to OSCILLATION mode (all together)");
      } else if (mode == 2) {
        currentMode = WAVE;
        startTime = millis();
        Serial.println("Switched to WAVE mode (ripple effect)");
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
  selectMuxChannel(MOTOR1_CHANNEL);
  setupMotor(motor1, driver1, sensor1, continuousAngle1, prevAngle1, center_angle1);
  
  //motor setup
  selectMuxChannel(MOTOR2_CHANNEL);
  setupMotor(motor2, driver2, sensor2, continuousAngle2, prevAngle2, center_angle2);

  selectMuxChannel(MOTOR3_CHANNEL);
  setupMotor(motor3, driver3, sensor3, continuousAngle3, prevAngle3, center_angle3);

  startTime = millis();
  Serial.println("System Ready. Commands: MODE 0 (spring), 1 (oscillation), 2 (wave)");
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
  selectMuxChannel(MOTOR1_CHANNEL);
  motor1.loopFOC();

  selectMuxChannel(MOTOR2_CHANNEL);
  motor2.loopFOC();

  selectMuxChannel(MOTOR3_CHANNEL);
  motor3.loopFOC();
  
  float torque1, torque2, torque3;
  
  if (currentMode == SPRING) {
    //spring mode
    selectMuxChannel(MOTOR1_CHANNEL);
    torque1 = computeTorque(continuousAngle1, prevAngle1, sensor1, center_angle1);
    
    selectMuxChannel(MOTOR2_CHANNEL);
    torque2 = computeTorque(continuousAngle2, prevAngle2, sensor2, center_angle2);
    
    selectMuxChannel(MOTOR3_CHANNEL);
    torque3 = computeTorque(continuousAngle3, prevAngle3, sensor3, center_angle3);
  } 
  else {  //oscillation or wave mode
    float time = (millis() - startTime) / 1000.0;
    float amplitude = 1.57;  //90 degrees
    
    //read raw sensor angles
    selectMuxChannel(MOTOR1_CHANNEL);
    float raw1 = sensor1.getAngle();
    selectMuxChannel(MOTOR2_CHANNEL);
    float raw2 = sensor2.getAngle();
    selectMuxChannel(MOTOR3_CHANNEL);
    float raw3 = sensor3.getAngle();
    
    float target_offset1, target_offset2, target_offset3;
    
    if (currentMode == OSCILLATION) {
        //all motors in sync
        target_offset1 = amplitude * abs(sin(2 * PI * oscFrequency * time));
        target_offset2 = target_offset1;
        target_offset3 = target_offset1;
    } 
    else { //wave - motors out of phase
        float phase2 = 2.094;  //120 degrees in radians
        float phase3 = 4.188;  //240 degrees in radians
        
        target_offset1 = amplitude * abs(sin(2 * PI * oscFrequency * time));
        target_offset2 = amplitude * abs(sin(2 * PI * oscFrequency * time + phase2));
        target_offset3 = amplitude * abs(sin(2 * PI * oscFrequency * time + phase3));
    }
    
    float target1 = center_angle1 + target_offset1;
    float target2 = center_angle2 + target_offset2;
    float target3 = center_angle3 + target_offset3;
    
    //P-controller
    float kp = 6.0;
    
    torque1 = kp * (target1 - raw1);
    torque2 = kp * (target2 - raw2);
    torque3 = kp * (target3 - raw3);
    
    //add damping
    float damping = 0.15;
    torque1 -= damping * motor1.shaft_velocity;
    torque2 -= damping * motor2.shaft_velocity;
    torque3 -= damping * motor3.shaft_velocity;
    
    //apply torque limits
    torque1 = constrain(torque1, -maxTorque, maxTorque);
    torque2 = constrain(torque2, -maxTorque, maxTorque);
    torque3 = constrain(torque3, -maxTorque, maxTorque);
  }

  //apply torques to motors
  selectMuxChannel(MOTOR1_CHANNEL);
  motor1.move(torque1);
  
  selectMuxChannel(MOTOR2_CHANNEL);
  motor2.move(torque2);
  
  selectMuxChannel(MOTOR3_CHANNEL);
  motor3.move(torque3);
  
  //handle serial commands
  handleSerialCommands();

  //debug
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint > 1000) {
    Serial.print("Mode: ");
    if (currentMode == SPRING) Serial.print("SPRING");
    else if (currentMode == OSCILLATION) Serial.print("OSCILLATION");
    else Serial.print("WAVE");
    Serial.print(" | M1: "); Serial.print(torque1);
    Serial.print(" M2: "); Serial.print(torque2);
    Serial.print(" M3: "); Serial.println(torque3);
    lastPrint = millis();
  }
}