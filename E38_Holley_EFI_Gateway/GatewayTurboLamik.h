#pragma once
#include <cstdint>

namespace GatewayTurboLamik
{
// Set the TCU's Stream V2 RX base to the same 11-bit ID.
constexpr uint16_t BaseRxId = 0x600;
constexpr unsigned FrameCount = 2;
constexpr uint8_t BrakePedalActive = 1U << 2;
static_assert(BaseRxId <= 0x7FE, "Both TurboLamik IDs must fit standard CAN");

bool prepareFrame(unsigned index, uint32_t nowUs, uint8_t (&data)[8]);
}
