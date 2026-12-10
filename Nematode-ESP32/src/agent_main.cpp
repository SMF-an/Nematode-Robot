#include <Arduino.h>
#include <stdlib.h>
#include <string.h>
#include <Wire.h>

#include "lobot_servo_protocol.h"

namespace {

constexpr int kServoTxPin = 17;
constexpr int kServoRxPin = 16;
constexpr uint32_t kServoBaud = 9600;
constexpr int kLightSdaPin = 21;
constexpr int kLightSclPin = 22;
constexpr uint8_t kBh1750Address = 0x23;
constexpr uint8_t kBh1750ContinuousHighResMode = 0x10;
constexpr uint32_t kPcBaud = 115200;
constexpr uint32_t kWatchdogMs = 3000;
constexpr uint16_t kRemoteMoveMs = 50;
constexpr uint16_t kNeutralMoveMs = 500;
constexpr size_t kLineCapacity = 160;

uint16_t g_centers[lobot::kServoCount];
uint32_t g_lastHeartbeatMs = 0;
bool g_heartbeatSeen = false;
char g_line[kLineCapacity];
size_t g_lineLength = 0;
bool g_discardLine = false;
bool g_lightSensorAvailable = false;

bool beginLightSensor() {
  Wire.begin(kLightSdaPin, kLightSclPin);
  Wire.beginTransmission(kBh1750Address);
  Wire.write(kBh1750ContinuousHighResMode);
  return Wire.endTransmission() == 0;
}

bool readLightIntensityLux(float *lux) {
  const uint8_t bytesRead = Wire.requestFrom(kBh1750Address, static_cast<uint8_t>(2));
  if (bytesRead != 2 || Wire.available() < 2) {
    while (Wire.available() > 0) {
      Wire.read();
    }
    return false;
  }
  const uint16_t raw = (static_cast<uint16_t>(Wire.read()) << 8) |
      static_cast<uint16_t>(Wire.read());
  *lux = static_cast<float>(raw) / 1.2f;
  return true;
}

void sendError(const char *reason) {
  Serial.print("ERR,");
  Serial.println(reason);
}

void sendCenters(uint16_t durationMs) {
  lobot::sendMove(Serial2, g_centers, durationMs);
}

bool splitCsv(char *line, char *tokens[], size_t tokenCapacity, size_t *tokenCount) {
  if (tokenCapacity == 0) {
    return false;
  }
  size_t count = 1;
  tokens[0] = line;
  for (char *cursor = line; *cursor != '\0'; ++cursor) {
    if (*cursor == ',') {
      *cursor = '\0';
      if (count >= tokenCapacity) {
        return false;
      }
      tokens[count++] = cursor + 1;
    }
  }
  *tokenCount = count;
  return true;
}

bool parseLongToken(const char *token, long *value) {
  if (token == nullptr || *token == '\0') {
    return false;
  }
  char *end = nullptr;
  const long parsed = strtol(token, &end, 10);
  if (end == token || *end != '\0') {
    return false;
  }
  *value = parsed;
  return true;
}

void sendObserveResponse() {
  uint16_t measured[lobot::kServoCount];
  const bool feedbackAvailable = lobot::readPositions(Serial2, measured);
  float lightIntensityLux = 0.0f;
  const bool lightAvailable = g_lightSensorAvailable && readLightIntensityLux(&lightIntensityLux);
  Serial.print("OBS,");
  Serial.print(feedbackAvailable ? 1 : 0);
  if (feedbackAvailable) {
    for (uint8_t i = 0; i < lobot::kServoCount; ++i) {
      Serial.print(',');
      Serial.print(measured[i]);
    }
  }
  Serial.print(',');
  Serial.print(lightAvailable ? 1 : 0);
  if (lightAvailable) {
    Serial.print(',');
    Serial.print(lightIntensityLux, 1);
  }
  Serial.println();
}

void processLine(char *line) {
  char *tokens[22];
  size_t tokenCount = 0;
  if (!splitCsv(line, tokens, sizeof(tokens) / sizeof(tokens[0]), &tokenCount)) {
    sendError("TOO_MANY_FIELDS");
    return;
  }

  if (strcmp(tokens[0], "INFO") == 0 && tokenCount == 1) {
    Serial.println("READY,AGENT,1");
    return;
  }
  if (strcmp(tokens[0], "PING") == 0 && tokenCount == 1) {
    g_lastHeartbeatMs = millis();
    g_heartbeatSeen = true;
    return;
  }
  if (strcmp(tokens[0], "CONFIG") == 0) {
    if (tokenCount != 1 + lobot::kServoCount) {
      sendError("BAD_CONFIG_COUNT");
      return;
    }
    uint16_t nextCenters[lobot::kServoCount];
    for (uint8_t i = 0; i < lobot::kServoCount; ++i) {
      long center = 0;
      if (!parseLongToken(tokens[1 + i], &center) || center < lobot::kPositionMin ||
          center > lobot::kPositionMax) {
        sendError("BAD_CONFIG_VALUE");
        return;
      }
      nextCenters[i] = static_cast<uint16_t>(center);
    }
    for (uint8_t i = 0; i < lobot::kServoCount; ++i) {
      g_centers[i] = nextCenters[i];
    }
    Serial.println("OK,CONFIG");
    return;
  }
  if (strcmp(tokens[0], "ACT") == 0) {
    if (tokenCount != 1 + lobot::kServoCount) {
      sendError("BAD_ACT_COUNT");
      return;
    }
    if (!g_heartbeatSeen || millis() - g_lastHeartbeatMs > kWatchdogMs) {
      sendError("NO_HEARTBEAT");
      return;
    }
    uint16_t positions[lobot::kServoCount];
    for (uint8_t i = 0; i < lobot::kServoCount; ++i) {
      long position = 0;
      if (!parseLongToken(tokens[1 + i], &position) || position < lobot::kPositionMin ||
          position > lobot::kPositionMax) {
        sendError("BAD_POSITION");
        return;
      }
      positions[i] = static_cast<uint16_t>(position);
    }
    g_lastHeartbeatMs = millis();
    lobot::sendMove(Serial2, positions, kRemoteMoveMs);
    Serial.println("OK,ACT");
    return;
  }
  if (strcmp(tokens[0], "OBS") == 0 && tokenCount == 1) {
    sendObserveResponse();
    return;
  }
  if (strcmp(tokens[0], "STOP") == 0 && tokenCount == 1) {
    sendCenters(kNeutralMoveMs);
    Serial.println("OK,STOP");
    return;
  }

  sendError("UNKNOWN_COMMAND");
}

void processPcSerial() {
  while (Serial.available() > 0) {
    const char value = static_cast<char>(Serial.read());
    if (g_discardLine) {
      if (value == '\n') {
        g_discardLine = false;
        g_lineLength = 0;
        sendError("LINE_TOO_LONG");
      }
      continue;
    }
    if (value == '\n') {
      g_line[g_lineLength] = '\0';
      if (g_lineLength > 0 && g_line[g_lineLength - 1] == '\r') {
        g_line[g_lineLength - 1] = '\0';
      }
      processLine(g_line);
      g_lineLength = 0;
    } else if (g_lineLength + 1 < sizeof(g_line)) {
      g_line[g_lineLength++] = value;
    } else {
      g_discardLine = true;
      g_lineLength = 0;
    }
  }
}

void initializeServoConfig() {
  for (uint8_t i = 0; i < lobot::kServoCount; ++i) {
    g_centers[i] = 500;
  }
}

}  // namespace

void setup() {
  initializeServoConfig();
  Serial.begin(kPcBaud);
  Serial2.begin(kServoBaud, SERIAL_8N1, kServoRxPin, kServoTxPin);
  g_lightSensorAvailable = beginLightSensor();
  Serial.println(g_lightSensorAvailable ? "BH1750 ready on 0x23" : "BH1750 not detected on 0x23");
  sendCenters(1000);
  delay(1000);
}

void loop() {
  processPcSerial();
  if (g_heartbeatSeen && millis() - g_lastHeartbeatMs > kWatchdogMs) {
    g_heartbeatSeen = false;
    sendCenters(kNeutralMoveMs);
  }
}
