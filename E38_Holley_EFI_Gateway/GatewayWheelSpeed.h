#pragma once
#include <Arduino.h>

constexpr uint32_t WheelFrameTimeoutUs = 100000;

void recordGmWheelCounts(bool driven, const byte *data);
void publishWheelSpeeds();
