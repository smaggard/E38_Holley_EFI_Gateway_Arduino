#pragma once
#include <cstdint>

void recordHolleyTransmissionState(bool isPark, double rounded);
void publishGmTransmission(uint32_t now);
