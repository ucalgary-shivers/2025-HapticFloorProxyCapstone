// PROTOTYPE — HID-only motor control firmware.
// All communication over HID reports (command/telemetry/mode/PID).
// No Serial/CDC — everything goes through the HID interface.

#include <Arduino.h>
#include <SimpleFOC.h>
#include <USB.h>
#include <USBHID.h>
#include <freertos/queue.h>

static const unsigned long COMMAND_TIMEOUT_US = 250000;

static const uint8_t MODE_TORQUE   = 0;
static const uint8_t MODE_POSITION = 1;
static float kp = 8.0f;
static float damping = 0.15f;
static float maxTorque = 8.0f;
static float filterAlpha = 0.15f;

#define IN1 8
#define IN2 3
#define IN3 46
#define EN  9

static MagneticSensorI2C sensor = MagneticSensorI2C(AS5600_I2C);
static BLDCMotor motor = BLDCMotor(11);
static BLDCDriver3PWM driver = BLDCDriver3PWM(IN1, IN2, IN3, EN);

struct Command {
  float value;
  uint32_t seq;
  unsigned long cmdRecvUs;
};

static QueueHandle_t cmdQueue;
static unsigned long lastCommandUs = 0;
static bool commandActive = false;
static float currentTorque = 0.0f;
static uint8_t currentMode = MODE_POSITION;
static volatile uint8_t requestedMode = MODE_POSITION;
static float targetPosition = 0.0f;
static volatile bool modeSwitchPending = false;
static float filteredValue = 0.0f;
static bool filterInitialized = false;

static void applyRequestedMode(uint8_t mode) {
  currentMode = mode;
  currentTorque = 0.0f;
  targetPosition = motor.shaft_angle;
  filterInitialized = false;
  commandActive = false;
  lastCommandUs = micros();
}

static float clampTorque(float torque) {
  if (torque > maxTorque) return maxTorque;
  if (torque < -maxTorque) return -maxTorque;
  return torque;
}

// ---------------------------------------------------------------------
// HID report descriptor: vendor-defined usage page, 4 report IDs.
// IN report (id 1): 28 bytes -> position,velocity,torque (f32 x3)
//                    + telem_us,cmd_recv_us,dequeue_us,seq (u32 x4)
// OUT report (id 2): 8 bytes -> seq (u32) + value (f32)      [command]
// OUT report (id 3): 1 byte  -> mode                          [mode select]
// OUT report (id 4): 16 bytes -> kp,damping,maxTorque,filterAlpha (f32 x4)
// ---------------------------------------------------------------------
static const uint8_t HID_REPORT_DESCRIPTOR[] = {
  0x06, 0x00, 0xFF,        // Usage Page (Vendor Defined 0xFF00)
  0x09, 0x01,              // Usage (0x01)
  0xA1, 0x01,              // Collection (Application)

    0x85, 0x01,            //   Report ID (1) - telemetry IN
    0x09, 0x02,
    0x15, 0x00,
    0x26, 0xFF, 0x00,
    0x75, 0x08,
    0x95, 0x1C,            //   Report Count (28)
    0x81, 0x02,            //   Input (Data,Var,Abs)

    0x85, 0x02,            //   Report ID (2) - command OUT
    0x09, 0x03,
    0x15, 0x00,
    0x26, 0xFF, 0x00,
    0x75, 0x08,
    0x95, 0x08,            //   Report Count (8)
    0x91, 0x02,            //   Output (Data,Var,Abs)

    0x85, 0x03,            //   Report ID (3) - mode OUT
    0x09, 0x04,
    0x15, 0x00,
    0x26, 0xFF, 0x00,
    0x75, 0x08,
    0x95, 0x01,            //   Report Count (1)
    0x91, 0x02,

    0x85, 0x04,            //   Report ID (4) - PID params OUT
    0x09, 0x05,
    0x15, 0x00,
    0x26, 0xFF, 0x00,
    0x75, 0x08,
    0x95, 0x10,            //   Report Count (16)
    0x91, 0x02,

  0xC0                     // End Collection
};

class MotorHID : public USBHIDDevice {
public:
  MotorHID() {
    hid.addDevice(this, sizeof(HID_REPORT_DESCRIPTOR));
  }

  void begin() {
    hid.begin();
  }

  uint16_t _onGetDescriptor(uint8_t *buffer) override {
    memcpy(buffer, HID_REPORT_DESCRIPTOR, sizeof(HID_REPORT_DESCRIPTOR));
    return sizeof(HID_REPORT_DESCRIPTOR);
  }

  // Called by the USB/TinyUSB task whenever the host sends an OUT report.
  void _onOutput(uint8_t report_id, const uint8_t *buffer, uint16_t len) override {
    if (report_id == 2 && len >= 8) {
      Command cmd;
      memcpy(&cmd.seq, buffer, 4);
      memcpy(&cmd.value, buffer + 4, 4);
      cmd.cmdRecvUs = micros();
      xQueueOverwrite(cmdQueue, &cmd);
    } else if (report_id == 3 && len >= 1) {
      requestedMode = buffer[0];
      modeSwitchPending = true;
    } else if (report_id == 4 && len >= 16) {
      memcpy(&kp,           buffer,      4);
      memcpy(&damping,      buffer + 4,  4);
      memcpy(&maxTorque,    buffer + 8,  4);
      memcpy(&filterAlpha,  buffer + 12, 4);
    }
  }

  bool sendTelemetry(const uint8_t *data, size_t len) {
    return hid.SendReport(1, data, len);
  }

private:
  USBHID hid;
};

static MotorHID motorHid;

#pragma pack(push, 1)
struct TelemetryReport {
  float    position;
  float    velocity;
  float    torque;
  uint32_t telemUs;
  uint32_t cmdRecvUs;
  uint32_t dequeueUs;
  uint32_t seq;
};
#pragma pack(pop)

static void focTask(void *parameter) {
  TelemetryReport telemBuf;

  for (;;) {
    if (modeSwitchPending) {
      applyRequestedMode(requestedMode);
      xQueueReset(cmdQueue);
      modeSwitchPending = false;
    }

    Command cmd;
    bool gotCmd = (xQueueReceive(cmdQueue, &cmd, 0) == pdTRUE);
    unsigned long dequeueUs = 0;
    if (gotCmd) {
      dequeueUs = micros();
      lastCommandUs = dequeueUs;
      commandActive = true;

      if (!filterInitialized) {
        filteredValue = cmd.value;
        filterInitialized = true;
      } else {
        filteredValue = filteredValue * (1.0f - filterAlpha) + cmd.value * filterAlpha;
      }
      if (currentMode == MODE_TORQUE) {
        currentTorque = filteredValue;
      } else {
        targetPosition = filteredValue;
      }
    }

    if (commandActive && (micros() - lastCommandUs > COMMAND_TIMEOUT_US)) {
      commandActive = false;
      currentTorque = 0.0f;
      if (currentMode == MODE_POSITION) {
        targetPosition = motor.shaft_angle;
      }
    }

    motor.loopFOC();
    float appliedTorque;
    if (currentMode == MODE_POSITION) {
      appliedTorque = clampTorque(kp * (targetPosition - motor.shaft_angle) - damping * motor.shaft_velocity);
    } else {
      appliedTorque = clampTorque(currentTorque);
    }
    motor.move(appliedTorque);

    unsigned long telemUs = micros();
    telemBuf.position   = motor.shaft_angle;
    telemBuf.velocity   = motor.shaft_velocity;
    telemBuf.torque     = appliedTorque;
    telemBuf.telemUs    = (uint32_t)telemUs;
    telemBuf.cmdRecvUs  = gotCmd ? (uint32_t)cmd.cmdRecvUs : 0;
    telemBuf.dequeueUs  = gotCmd ? (uint32_t)dequeueUs : 0;
    telemBuf.seq        = gotCmd ? cmd.seq : 0;
    motorHid.sendTelemetry((const uint8_t*)&telemBuf, sizeof(telemBuf));
  }
}

void setup() {
  USB.VID(0x303A);
  USB.PID(0x8123);
  USB.begin();

  motorHid.begin();

  Wire.begin(48, 47);
  Wire.setClock(400000);

  sensor.init();
  motor.linkSensor(&sensor);

  driver.voltage_power_supply = 24;
  driver.voltage_limit = 20;
  driver.init();

  motor.linkDriver(&driver);
  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motor.controller = MotionControlType::torque;
 	
  motor.current_limit = 1.4;
  motor.voltage_limit = 18;
  motor.velocity_limit = 115;
  motor.phase_resistance = 7.2;
  motor.phase_inductance = 0.0026;


  motor.PID_velocity.P = 0.05f;
  motor.PID_velocity.I = 0.02f;
  motor.PID_velocity.D = 0;
  motor.LPF_velocity.Tf = 0.05f;
  motor.current_sense = nullptr;
  motor.init();
  motor.initFOC();
  applyRequestedMode(currentMode);

  cmdQueue = xQueueCreate(1, sizeof(Command));
  lastCommandUs = micros();

  xTaskCreatePinnedToCore(focTask, "foc", 4096, nullptr, 2, nullptr, 1);
}

void loop() {
  vTaskDelete(nullptr);
}