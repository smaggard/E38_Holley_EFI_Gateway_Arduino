#pragma once
#include <cstdint>

struct CanSample
{
  float value = 0;
  uint32_t receivedAt = 0;
  bool valid = false;
  bool staleReported = false;

  bool fresh(uint32_t now, uint32_t maxAgeMs = 500) const
  {
    return valid && now - receivedAt <= maxAgeMs;
  }
};

// Decoded CAN values are owned by the firmware loop. Other tasks use dashboard snapshots.
extern CanSample engineRpm, averageAfr, fuelFlow, manifoldPressure, barometricPressure, ethanolPercent;
extern CanSample pedalPosition, engineCoolantF, estimatedEngineTorqueNm;
extern CanSample converterSlip, converterPressure, transmissionTemperature, inputShaftSpeed;
extern CanSample gmFuelLevelPercent, gmAcIndicator, gmAcHighSideKpa, gmSteeringRate;
extern CanSample gmBrakeInitialTravel;
extern bool transmissionTemperatureSeen;

constexpr uint32_t GmFuelLevelMaxAgeMs = 1500;
constexpr float GasolineSpecificGravity = 0.750f;
