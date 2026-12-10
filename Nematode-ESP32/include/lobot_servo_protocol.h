#pragma once

#include <Arduino.h>

namespace lobot {

constexpr uint8_t kFirstServoId = 1;
constexpr uint8_t kServoCount = 10;
constexpr uint16_t kPositionMin = 0;
constexpr uint16_t kPositionMax = 1000;
constexpr uint8_t kFrameHeader = 0x55;
constexpr uint8_t kMoveCommand = 0x03;
constexpr uint8_t kPositionReadCommand = 0x15;

inline void sendMove(HardwareSerial &serial, const uint16_t positions[kServoCount],
                     uint16_t durationMs) {
  constexpr uint8_t dataLength = kServoCount * 3 + 5;
  uint8_t frame[dataLength + 2];
  frame[0] = kFrameHeader;
  frame[1] = kFrameHeader;
  frame[2] = dataLength;
  frame[3] = kMoveCommand;
  frame[4] = kServoCount;
  frame[5] = static_cast<uint8_t>(durationMs & 0xFF);
  frame[6] = static_cast<uint8_t>((durationMs >> 8) & 0xFF);

  size_t offset = 7;
  for (uint8_t i = 0; i < kServoCount; ++i) {
    const uint16_t position = constrain(positions[i], kPositionMin, kPositionMax);
    frame[offset++] = static_cast<uint8_t>(kFirstServoId + i);
    frame[offset++] = static_cast<uint8_t>(position & 0xFF);
    frame[offset++] = static_cast<uint8_t>((position >> 8) & 0xFF);
  }
  serial.write(frame, sizeof(frame));
}

inline bool readByteUntil(HardwareSerial &serial, uint8_t *value, uint32_t deadlineMs) {
  while (static_cast<int32_t>(deadlineMs - millis()) > 0) {
    if (serial.available() > 0) {
      const int nextByte = serial.read();
      if (nextByte >= 0) {
        *value = static_cast<uint8_t>(nextByte);
        return true;
      }
    }
    delay(1);
  }
  return false;
}

inline bool readPositions(HardwareSerial &serial, uint16_t positionsById[kServoCount],
                          uint32_t timeoutMs = 500) {
  while (serial.available() > 0) {
    serial.read();
  }

  uint8_t request[kServoCount + 5];
  request[0] = kFrameHeader;
  request[1] = kFrameHeader;
  request[2] = kServoCount + 3;
  request[3] = kPositionReadCommand;
  request[4] = kServoCount;
  for (uint8_t i = 0; i < kServoCount; ++i) {
    request[5 + i] = static_cast<uint8_t>(kFirstServoId + i);
  }
  serial.write(request, sizeof(request));
  serial.flush();

  const uint32_t deadlineMs = millis() + timeoutMs;
  uint8_t previous = 0;
  uint8_t current = 0;
  bool headerFound = false;
  while (readByteUntil(serial, &current, deadlineMs)) {
    if (previous == kFrameHeader && current == kFrameHeader) {
      headerFound = true;
      break;
    }
    previous = current;
  }
  if (!headerFound) {
    return false;
  }

  uint8_t dataLength = 0;
  if (!readByteUntil(serial, &dataLength, deadlineMs) || dataLength != kServoCount * 3 + 3) {
    return false;
  }

  // Response payload: command, count, then (ID, position-low, position-high) tuples.
  constexpr size_t kPayloadLength = kServoCount * 3 + 2;
  uint8_t payload[kPayloadLength];
  for (size_t i = 0; i < kPayloadLength; ++i) {
    if (!readByteUntil(serial, &payload[i], deadlineMs)) {
      return false;
    }
  }
  if (payload[0] != kPositionReadCommand || payload[1] != kServoCount) {
    return false;
  }

  bool seen[kServoCount] = {};
  for (uint8_t i = 0; i < kServoCount; ++i) {
    const size_t offset = 2 + static_cast<size_t>(i) * 3;
    const uint8_t servoId = payload[offset];
    if (servoId < kFirstServoId || servoId >= kFirstServoId + kServoCount) {
      return false;
    }
    const uint8_t index = servoId - kFirstServoId;
    if (seen[index]) {
      return false;
    }
    seen[index] = true;
    positionsById[index] = static_cast<uint16_t>(payload[offset + 1]) |
        (static_cast<uint16_t>(payload[offset + 2]) << 8);
    if (positionsById[index] > kPositionMax) {
      return false;
    }
  }
  for (uint8_t i = 0; i < kServoCount; ++i) {
    if (!seen[i]) {
      return false;
    }
  }
  return true;
}

}  // namespace lobot
