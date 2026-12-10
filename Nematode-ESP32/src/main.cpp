#include <Arduino.h>
#include <math.h>

#include "lobot_servo_protocol.h"

namespace {

constexpr int kServoTxPin = 17;
constexpr int kServoRxPin = 16;
constexpr uint32_t kServoBaud = 9600;

// Servo array order follows IDs 1..10 (tail to head).
uint16_t g_centers[lobot::kServoCount];
int8_t g_directions[lobot::kServoCount];

constexpr uint16_t kWaveAmplitude = 100;
constexpr uint32_t kWavePeriodMs = 2000;
constexpr uint32_t kUpdateIntervalMs = 50;
constexpr uint16_t kMoveDurationMs = kUpdateIntervalMs;
constexpr float kPhaseDirection = 1.0f;  // Set to -1.0f to reverse propagation.
constexpr float kPi = 3.14159265358979323846f;

uint32_t g_gaitStartMs = 0;
uint32_t g_lastUpdateMs = 0;

void sendCenterPose(uint16_t durationMs) {
  lobot::sendMove(Serial2, g_centers, durationMs);
}

void sendWavePose(uint32_t elapsedMs) {
  uint16_t positions[lobot::kServoCount];
  const float cyclePhase = 2.0f * kPi * static_cast<float>(elapsedMs % kWavePeriodMs) /
      static_cast<float>(kWavePeriodMs);

  for (uint8_t i = 0; i < lobot::kServoCount; ++i) {
    const float segmentPhase = cyclePhase + kPhaseDirection * static_cast<float>(i) *
        2.0f * kPi / static_cast<float>(lobot::kServoCount);
    const float target = static_cast<float>(g_centers[i]) +
        static_cast<float>(g_directions[i]) * static_cast<float>(kWaveAmplitude) *
            sinf(segmentPhase);
    positions[i] = static_cast<uint16_t>(constrain(
        lroundf(target), static_cast<long>(lobot::kPositionMin),
        static_cast<long>(lobot::kPositionMax)));
  }
  lobot::sendMove(Serial2, positions, kMoveDurationMs);
}

}  // namespace

void setup() {
  Serial.begin(115200);
  Serial2.begin(kServoBaud, SERIAL_8N1, kServoRxPin, kServoTxPin);

  for (uint8_t i = 0; i < lobot::kServoCount; ++i) {
    g_centers[i] = 500;
    g_directions[i] = 1;
  }

  Serial.println("Autonomous sine gait firmware");
  sendCenterPose(1000);
  delay(1000);
  g_gaitStartMs = millis();
}

void loop() {
  const uint32_t now = millis();
  if (now - g_lastUpdateMs >= kUpdateIntervalMs) {
    g_lastUpdateMs = now;
    sendWavePose(now - g_gaitStartMs);
  }
}
