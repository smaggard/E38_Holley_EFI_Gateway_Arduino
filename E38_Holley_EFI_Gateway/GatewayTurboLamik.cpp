#include "GatewayTurboLamik.h"
#include <Arduino.h>
#include <cmath>
#include "GatewaySignals.h"

namespace GatewayTurboLamik
{
constexpr uint32_t FrameIntervalUs = 20000;
constexpr uint16_t UseInternalTorque = 0x8000;
constexpr uint8_t BrakePedalActive = 1U << 2;
constexpr uint8_t IdleActive = 1U << 3;

static void putBigEndian(uint8_t *data, uint16_t value)
{
  data[0] = static_cast<uint8_t>(value >> 8);
  data[1] = static_cast<uint8_t>(value);
}

bool prepareFrame(unsigned index, uint32_t nowUs, uint8_t (&data)[8])
{
  static uint32_t lastAttemptUs[FrameCount]{};
  if (nowUs - lastAttemptUs[index] < FrameIntervalUs)
    return false;

  const uint32_t now = millis();
  if (!engineRpm.fresh(now) || !pedalPosition.fresh(now) ||
      !manifoldPressure.fresh(now) || manifoldPressure.value <= 0.0f)
    return false;

  if (index == 0)
  {
    putBigEndian(data, static_cast<uint16_t>(std::lround(engineRpm.value)));
    putBigEndian(data + 2, static_cast<uint16_t>(std::lround(manifoldPressure.value * 10.0f)));
    putBigEndian(data + 4, static_cast<uint16_t>(std::lround(pedalPosition.value * 10.0f)));
  }
  else
  {
    if (!engineCoolantF.fresh(now))
      return false;

    uint16_t torque = UseInternalTorque;
    if (estimatedEngineTorqueNm.fresh(now))
    {
      const float rounded = std::round(estimatedEngineTorqueNm.value);
      // Both signed extremes are reserved by the TCU.
      if (rounded >= -32767.0f && rounded <= 32766.0f)
        torque = static_cast<uint16_t>(static_cast<int16_t>(rounded));
    }
    putBigEndian(data, torque);
    const float coolantC = (engineCoolantF.value - 32.0f) * (5.0f / 9.0f);
    data[4] = static_cast<uint8_t>(std::lround(coolantC + 40.0f));
    if (pedalPosition.value == 0.0f)
      data[5] |= IdleActive;
    if (gmBrakeInitialTravel.fresh(now) && gmBrakeInitialTravel.value != 0.0f)
      data[5] |= BrakePedalActive;
  }
  // The caller zeroes the unused fields, including selector and shift requests.
  lastAttemptUs[index] = nowUs;
  return true;
}
}
