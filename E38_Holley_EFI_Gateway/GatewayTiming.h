#pragma once
#include <cstdint>

// Limit transmit attempts per CAN ID. A newer value replaces a pending one.
constexpr uint32_t HolleyMinSendIntervalUs = 19000;

// Keep the original schedule phase and skip missed ticks rather than bursting.
inline bool periodicTickDue(uint32_t now, uint32_t &lastTick, uint32_t interval)
{
  const uint32_t elapsed = now - lastTick;
  if (elapsed < interval)
    return false;

  lastTick += (elapsed / interval) * interval;
  return true;
}
