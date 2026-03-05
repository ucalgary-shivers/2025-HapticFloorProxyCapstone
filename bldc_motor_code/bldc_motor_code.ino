#include <Arduino.h>
#include <SimpleFOC.h>

// PIN CONFIG
#define IN1 8
#define IN2 3
#define IN3 46
#define EN 9

// SENSOR
MagneticSensorI2C sensor = MagneticSensorI2C(AS5600_I2C);

// MOTOR + DRIVER
BLDCMotor motor = BLDCMotor(11);
BLDCDriver3PWM driver = BLDCDriver3PWM(IN1, IN2, IN3, EN);

// STATE
float center_angle;
float filtered_velocity = 0;

// HAPTIC PARAMETERS
const float SPRING_K = 4.5f;
const float TORQUE_LIMIT = 1.4f;
const float DAMPING_D = 0.08f;
const float FINGER_FRICTION = 0.01f;
const float VELOCITY_FILTER_ALPHA = 0.05f;
const float DEAD_ZONE = 0.01f;

void setup()
{
    Serial.begin(115200);

    // SENSOR
    sensor.init();
    motor.linkSensor(&sensor);

    driver.voltage_power_supply = 12;
    driver.init();
    motor.linkDriver(&driver);

    motor.foc_modulation = FOCModulationType::SpaceVectorPWM;

    motor.controller = MotionControlType::torque;
    motor.torque_controller = TorqueControlType::voltage;

    motor.voltage_limit = 5;

    motor.LPF_velocity.Tf = 0.015;

    motor.motion_downsample = 1;

    // start FOC
    motor.init();
    motor.initFOC();

    center_angle = motor.shaft_angle;

    Serial.println("Fast snap-back haptic knob ready.");
}

void loop()
{
    motor.loopFOC();

    float position_error = center_angle - motor.shaft_angle;

    filtered_velocity =
        VELOCITY_FILTER_ALPHA * motor.shaft_velocity +
        (1.0f - VELOCITY_FILTER_ALPHA) * filtered_velocity;

    float spring_force = SPRING_K * position_error;

    float friction_force = FINGER_FRICTION * tanh(6.0f * filtered_velocity);

    float torque =
        spring_force
        - DAMPING_D * filtered_velocity
        - friction_force;

    if (fabs(position_error) < DEAD_ZONE)
        torque = 0;

    torque = constrain(torque, -TORQUE_LIMIT, TORQUE_LIMIT);

    motor.move(torque);
}