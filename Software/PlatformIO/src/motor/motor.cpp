#include <Arduino.h>
#include <SimpleFOC.h>
#include <esp_now.h>
#include <WiFi.h>
#include <freertos/queue.h>

static const uint32_t SERIAL_BAUD = 921600;
static const unsigned long COMMAND_TIMEOUT_MS = 250;

static const uint8_t GATEWAY_MAC[] = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF};

enum EspNowType : uint8_t {
  HELLO       = 0x01,
  ID_ASSIGN   = 0x02,
  COMMAND     = 0x03,
  TELEMETRY   = 0x04,
  DEBUG_DATA  = 0x05,
  MODE_SWITCH = 0x06,
  CLOCK_SYNC  = 0x07
};

typedef struct __attribute__((packed)) {
  uint8_t type;
  uint8_t version;
} HelloPacket;

typedef struct __attribute__((packed)) {
  uint8_t type;
  uint8_t id;
} IdAssignPacket;

typedef struct __attribute__((packed)) {
  uint8_t type;
  float value;
} CommandPacket;

typedef struct __attribute__((packed)) {
  uint8_t type;
  uint8_t id;
  float position;
  float velocity;
  float torque;
  uint32_t timestamp_ms;
} TelemetryPacket;

typedef struct __attribute__((packed)) {
  uint8_t type;
  uint8_t mode;
} ModeSwitchPacket;

typedef struct __attribute__((packed)) {
  uint8_t type;
  uint32_t gateway_millis;
} ClockSyncPacket;

static const uint8_t PROTOCOL_VERSION = 1;
static const uint8_t MODE_TORQUE   = 0;
static const uint8_t MODE_POSITION = 1;
static const float KP      = 6.0f;
static const float DAMPING = 0.15f;
static const float MAX_TORQUE = 1.5f;

#define IN1 8
#define IN2 3
#define IN3 46
#define EN  9

static MagneticSensorI2C sensor = MagneticSensorI2C(AS5600_I2C);
static BLDCMotor motor = BLDCMotor(11);
static BLDCDriver3PWM driver = BLDCDriver3PWM(IN1, IN2, IN3, EN);

static QueueHandle_t cmdQueue;
static portMUX_TYPE telemMux = portMUX_INITIALIZER_UNLOCKED;
static TelemetryPacket sharedTelem = {TELEMETRY, 0, 0.0f, 0.0f, 0.0f, 0};
static unsigned long lastCommandMs = 0;
static float currentTorque = 0.0f;
static bool gatewayPeerAdded = false;
static bool idAssigned = false;
static uint8_t assignedId = 0;
static uint8_t currentMode = MODE_TORQUE;
static volatile uint8_t requestedMode = MODE_TORQUE;
static float targetPosition = 0.0f;
static volatile bool modeSwitchPending = false;
static float filteredValue = 0.0f;
static bool filterInitialized = false;
static int32_t clockOffset = 0;

static void applyRequestedMode(uint8_t mode) {
  currentMode = mode;
  currentTorque = 0.0f;
  targetPosition = motor.shaft_angle;
  filterInitialized = false;
  lastCommandMs = millis();
}

static float clampTorque(float torque) {
  if (torque > MAX_TORQUE) return MAX_TORQUE;
  if (torque < -MAX_TORQUE) return -MAX_TORQUE;
  return torque;
}

static void addGatewayPeer() {
  if (esp_now_is_peer_exist(GATEWAY_MAC)) {
    gatewayPeerAdded = true;
    return;
  }
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, GATEWAY_MAC, 6);
  peer.channel = 0;
  peer.encrypt = false;
  if (esp_now_add_peer(&peer) == ESP_OK) {
    gatewayPeerAdded = true;
  } else {
    Serial.println("E,peer_add_failed");
  }
}

static void sendHello() {
  HelloPacket hello = {HELLO, PROTOCOL_VERSION};
  esp_err_t err = esp_now_send(GATEWAY_MAC, (uint8_t *)&hello, sizeof(hello));
  if (err != ESP_OK) {
    Serial.print("E,hello_send_failed,");
    Serial.println(err);
  }
}

static void OnDataRecv(const esp_now_recv_info_t *recv_info, const uint8_t *data, int len) {
  if (len <= 0) return;

  uint8_t packetType = data[0];

  if (packetType == ID_ASSIGN) {
    if (len != sizeof(IdAssignPacket)) return;
    const IdAssignPacket *assign = (const IdAssignPacket *)data;
    assignedId = assign->id;
    idAssigned = true;
    return;
  }

  if (packetType == COMMAND) {
    if (len != sizeof(CommandPacket)) return;
    const CommandPacket *cmd = (const CommandPacket *)data;
    float val = cmd->value;
    xQueueOverwrite(cmdQueue, &val);
    return;
  }

  if (packetType == MODE_SWITCH) {
    if (len != sizeof(ModeSwitchPacket)) return;
    const ModeSwitchPacket *ms = (const ModeSwitchPacket *)data;
    requestedMode = ms->mode;
    modeSwitchPending = true;
    return;
  }

  if (packetType == CLOCK_SYNC) {
    if (len != sizeof(ClockSyncPacket)) return;
    const ClockSyncPacket *cs = (const ClockSyncPacket *)data;
    clockOffset = (int32_t)cs->gateway_millis - (int32_t)millis();
    return;
  }
}

static void espnowTask(void *parameter) {
  unsigned long lastHelloResend = 0;
  unsigned long lastTelemSend = 0;
  static const unsigned long TELEM_INTERVAL_MS = 1;

  for (;;) {
    if (!gatewayPeerAdded) {
      addGatewayPeer();
    }

    if (!idAssigned) {
      if (gatewayPeerAdded) {
        sendHello();
      }
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }

    unsigned long now = millis();
    if (now - lastHelloResend >= 5000) {
      sendHello();
      lastHelloResend = now;
    }

    if (now - lastTelemSend >= TELEM_INTERVAL_MS) {
      TelemetryPacket packet;
      portENTER_CRITICAL(&telemMux);
      memcpy(&packet, &sharedTelem, sizeof(packet));
      portEXIT_CRITICAL(&telemMux);

      esp_now_send(GATEWAY_MAC, (uint8_t *)&packet, sizeof(packet));
      lastTelemSend = now;
    }

    vTaskDelay(1);
  }
}

static void focTask(void *parameter) {
  for (;;) {
    if (modeSwitchPending) {
      applyRequestedMode(requestedMode);
      xQueueReset(cmdQueue);
      modeSwitchPending = false;
    }

    float val;
    if (xQueueReceive(cmdQueue, &val, 0) == pdTRUE) {
      lastCommandMs = millis();
      if (!filterInitialized) {
        filteredValue = val;
        filterInitialized = true;
      } else {
        filteredValue = filteredValue * 0.85f + val * 0.15f;
      }
      if (currentMode == MODE_TORQUE) {
        currentTorque = filteredValue;
      } else {
        targetPosition = filteredValue;
      }
    }

    if (millis() - lastCommandMs > COMMAND_TIMEOUT_MS) {
      currentTorque = 0.0f;
      if (currentMode == MODE_POSITION) {
        targetPosition = motor.shaft_angle;
      }
    }

    motor.loopFOC();

    float appliedTorque;
    if (currentMode == MODE_POSITION) {
      appliedTorque = clampTorque(KP * (targetPosition - motor.shaft_angle) - DAMPING * motor.shaft_velocity);
    } else {
      appliedTorque = clampTorque(currentTorque);
    }
    motor.move(appliedTorque);

    portENTER_CRITICAL(&telemMux);
    sharedTelem.id = assignedId;
    sharedTelem.position = motor.shaft_angle;
    sharedTelem.velocity = motor.shaft_velocity;
    sharedTelem.torque = appliedTorque;
    sharedTelem.timestamp_ms = (uint32_t)((int32_t)millis() + clockOffset);
    portEXIT_CRITICAL(&telemMux);
  }
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  
  Wire.begin(48,47);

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
  motor.LPF_velocity.Tf = 0.05f;
  motor.current_sense = nullptr;
  motor.init();
  motor.initFOC();
  applyRequestedMode(currentMode);

  cmdQueue = xQueueCreate(1, sizeof(float));

  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK) {
    Serial.println("E,esp_now_init_failed");
    return;
  }
  esp_now_register_recv_cb(OnDataRecv);

  lastCommandMs = millis();

  xTaskCreatePinnedToCore(espnowTask, "espnow", 4096, nullptr, 1, nullptr, 0);
  xTaskCreatePinnedToCore(focTask, "foc", 4096, nullptr, 2, nullptr, 1);
}

void loop() {
  vTaskDelete(nullptr);
}
