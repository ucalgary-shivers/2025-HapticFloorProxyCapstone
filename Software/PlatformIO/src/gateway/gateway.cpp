#include <Arduino.h>
#include <esp_now.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <freertos/queue.h>

static const uint32_t SERIAL_BAUD = 921600;
static const unsigned long LEAVE_TIMEOUT_MS = 500;
static const int MAX_MOTORS = 6;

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

typedef struct {
  CommandPacket cmd;
  uint8_t destMac[6];
} RoutedCommand;

typedef struct {
  uint8_t mac[6];
  uint8_t id;
  unsigned long lastTelemMs;
  bool active;
} MotorEntry;

static MotorEntry motorMap[MAX_MOTORS];

static int findMotorByMac(const uint8_t *mac) {
  for (int i = 0; i < MAX_MOTORS; i++) {
    if (motorMap[i].active && memcmp(motorMap[i].mac, mac, 6) == 0) return i;
  }
  return -1;
}

static int findMotorById(uint8_t id) {
  for (int i = 0; i < MAX_MOTORS; i++) {
    if (motorMap[i].active && motorMap[i].id == id) return i;
  }
  return -1;
}

static int findEmptySlot() {
  for (int i = 0; i < MAX_MOTORS; i++) {
    if (!motorMap[i].active) return i;
  }
  return -1;
}

static int findInactiveByMac(const uint8_t *mac) {
  for (int i = 0; i < MAX_MOTORS; i++) {
    if (!motorMap[i].active && memcmp(motorMap[i].mac, mac, 6) == 0) return i;
  }
  return -1;
}

static uint8_t assignNextId() {
  bool used[MAX_MOTORS + 1] = {false};
  for (int i = 0; i < MAX_MOTORS; i++) {
    if (motorMap[i].active) used[motorMap[i].id] = true;
  }
  for (uint8_t id = 1; id <= MAX_MOTORS; id++) {
    if (!used[id]) return id;
  }
  return 0;
}

static QueueHandle_t cmdQueue;
static QueueHandle_t telemQueue;
static QueueHandle_t modeQueue;
static bool telemFull = true;
static uint8_t lastMode = 0;

static void addPeer(const uint8_t *mac) {
  if (esp_now_is_peer_exist(mac)) return;
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, mac, 6);
  peer.channel = 0;
  peer.encrypt = false;
  esp_now_add_peer(&peer);
}

static void OnDataRecv(const esp_now_recv_info_t *recv_info, const uint8_t *data, int len) {
  const uint8_t *srcMac = recv_info->src_addr;

  if (len == sizeof(HelloPacket)) {
    const HelloPacket *hello = (const HelloPacket *)data;
    if (hello->type != HELLO) return;

    int idx = findMotorByMac(srcMac);
    if (idx >= 0) {
      motorMap[idx].lastTelemMs = millis();
      IdAssignPacket reply = {ID_ASSIGN, motorMap[idx].id};
      esp_now_send(srcMac, (uint8_t *)&reply, sizeof(reply));
      return;
    }

    int inactiveIdx = findInactiveByMac(srcMac);
    uint8_t motorId;
    if (inactiveIdx >= 0) {
      motorMap[inactiveIdx].active = true;
      motorMap[inactiveIdx].lastTelemMs = millis();
      motorId = motorMap[inactiveIdx].id;
    } else {
      motorId = assignNextId();
      if (motorId == 0) return;

      int slot = findEmptySlot();
      if (slot < 0) return;

      memcpy(motorMap[slot].mac, srcMac, 6);
      motorMap[slot].id = motorId;
      motorMap[slot].active = true;
      motorMap[slot].lastTelemMs = millis();
    }

    addPeer(srcMac);

    IdAssignPacket reply = {ID_ASSIGN, motorId};
    esp_now_send(srcMac, (uint8_t *)&reply, sizeof(reply));

    ModeSwitchPacket ms = {MODE_SWITCH, lastMode};
    esp_now_send(srcMac, (uint8_t *)&ms, sizeof(ms));

    Serial.print("JOIN,");
    Serial.println(motorId);
    return;
  }

  if (len == sizeof(TelemetryPacket)) {
    const TelemetryPacket *t = (const TelemetryPacket *)data;
    if (t->type != TELEMETRY) return;

    int idx = findMotorByMac(srcMac);
    if (idx < 0) return;
    motorMap[idx].lastTelemMs = millis();

    TelemetryPacket copy;
    memcpy(&copy, data, sizeof(copy));
    xQueueSendToBack(telemQueue, &copy, 0);
    return;
  }

}

static void espnowTask(void *parameter) {
  unsigned long lastClockSyncMs = 0;

  for (;;) {
    RoutedCommand rc;
    while (xQueueReceive(cmdQueue, &rc, 0) == pdTRUE) {
      int idx = findMotorByMac(rc.destMac);
      if (idx >= 0) {
        esp_now_send(rc.destMac, (uint8_t *)&rc.cmd, sizeof(rc.cmd));
      }
    }

    ModeSwitchPacket ms;
    if (xQueueReceive(modeQueue, &ms, 0) == pdTRUE) {
      for (int i = 0; i < MAX_MOTORS; i++) {
        if (motorMap[i].active) {
          esp_now_send(motorMap[i].mac, (uint8_t *)&ms, sizeof(ms));
        }
      }
    }

    unsigned long now = millis();
    if (now - lastClockSyncMs >= 10) {
      ClockSyncPacket cs;
      cs.type = CLOCK_SYNC;
      cs.gateway_millis = now;
      for (int i = 0; i < MAX_MOTORS; i++) {
        if (motorMap[i].active) {
          esp_now_send(motorMap[i].mac, (uint8_t *)&cs, sizeof(cs));
        }
      }
      lastClockSyncMs = now;
    }

    for (int i = 0; i < MAX_MOTORS; i++) {
      if (motorMap[i].active && (now - motorMap[i].lastTelemMs > LEAVE_TIMEOUT_MS)) {
        motorMap[i].active = false;
        Serial.print("LEAVE,");
        Serial.println(motorMap[i].id);
      }
    }

    vTaskDelay(1);
  }
}

static void serialTask(void *parameter) {
  static char line[128];
  static size_t idx = 0;

  for (;;) {
    while (Serial.available() > 0) {
      char c = Serial.read();
      if (c == '\r') continue;

      if (c != '\n') {
        if (idx < sizeof(line) - 1) line[idx++] = c;
        continue;
      }

      line[idx] = '\0';
      idx = 0;
      if (line[0] == '\0') continue;

      if (line[0] == 'V' && line[1] == ',') {
        char *rest = line + 2;
        char *token = strtok(rest, ",");
        while (token != nullptr) {
          int id = atoi(token);
          token = strtok(nullptr, ",");
          if (token == nullptr) break;
          float val = atof(token);

          int motorIdx = findMotorById((uint8_t)id);
          if (motorIdx >= 0) {
            RoutedCommand rc;
            rc.cmd.type = COMMAND;
            rc.cmd.value = val;
            memcpy(rc.destMac, motorMap[motorIdx].mac, 6);
            xQueueSendToBack(cmdQueue, &rc, 0);
          }

          token = strtok(nullptr, ",");
        }
      } else if (strncmp(line, "MODE,", 5) == 0) {
        const char *modeStr = line + 5;
        ModeSwitchPacket ms;
        ms.type = MODE_SWITCH;
        if (strcmp(modeStr, "TORQUE") == 0) {
          ms.mode = 0;
        } else if (strcmp(modeStr, "POSITION") == 0) {
          ms.mode = 1;
        } else {
          continue;
        }
        lastMode = ms.mode;
        xQueueOverwrite(modeQueue, &ms);
      } else if (strcmp(line, "TELEM,FULL") == 0) {
        telemFull = true;
      } else if (strcmp(line, "TELEM,POS") == 0) {
        telemFull = false;
      }
    }

    TelemetryPacket batch[MAX_MOTORS];
    int batchCount = 0;
    TelemetryPacket telem;
    while (xQueueReceive(telemQueue, &telem, 0) == pdTRUE && batchCount < MAX_MOTORS) {
      batch[batchCount++] = telem;
    }
    if (batchCount > 0) {
      Serial.print("T");
      for (int i = 0; i < batchCount; i++) {
        Serial.print(",");
        Serial.print(batch[i].id);
        Serial.print(",");
        Serial.print(batch[i].timestamp_ms);
        Serial.print(",");
        Serial.print(batch[i].position, 4);
        if (telemFull) {
          Serial.print(",");
          Serial.print(batch[i].velocity, 4);
          Serial.print(",");
          Serial.print(batch[i].torque, 4);
        }
      }
      Serial.println();
    }

    vTaskDelay(1);
  }
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  cmdQueue = xQueueCreate(MAX_MOTORS, sizeof(RoutedCommand));
  telemQueue = xQueueCreate(MAX_MOTORS * 3, sizeof(TelemetryPacket));
  modeQueue = xQueueCreate(1, sizeof(ModeSwitchPacket));

  uint8_t gatewayMac[] = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF};

  WiFi.mode(WIFI_STA);
  esp_wifi_set_mac(WIFI_IF_STA, gatewayMac);

  if (esp_now_init() != ESP_OK) {
    Serial.println("E,esp_now_init_failed");
    return;
  }
  esp_now_register_recv_cb(OnDataRecv);

  xTaskCreatePinnedToCore(espnowTask, "espnow", 4096, nullptr, 1, nullptr, 0);
  xTaskCreatePinnedToCore(serialTask, "serial", 4096, nullptr, 1, nullptr, 1);
}

void loop() {
  vTaskDelete(nullptr);
}
