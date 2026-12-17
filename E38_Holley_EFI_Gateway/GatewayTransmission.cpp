#include "GatewayTransmission.h"
#include <cmath>
#include "Dashboard.h"
#include "GatewayCan.h"
#include "GatewayCanIds.h"
#include "GatewaySignals.h"
#include "GatewayTiming.h"

constexpr uint32_t GmShaftStatusIntervalUs = 12500;
constexpr uint32_t GmGearStatusIntervalMs = 25;
constexpr uint32_t GmFluidTemperatureIntervalMs = 500;
constexpr uint32_t GmDiagnosticsIntervalMs = 1000;

CanSample converterSlip, converterPressure, transmissionTemperature, inputShaftSpeed;
bool transmissionTemperatureSeen = false;

static CanSample holleyGearSample;
static bool parkFlag = true;
static uint32_t gearChangedAt = 0;
static bool gearSettling = true;

void recordHolleyTransmissionState(bool isPark, double rounded)
{
  if (isPark)
    parkFlag = rounded != 0;
  else
  {
    const float gear = static_cast<float>(std::trunc(rounded));
    const uint32_t now = millis();
    if (!holleyGearSample.fresh(now) || gear != holleyGearSample.value)
    {
      gearChangedAt = now;
      gearSettling = true;
    }
    holleyGearSample.value = gear;
    holleyGearSample.receivedAt = now;
    holleyGearSample.valid = true;
  }
}

static bool isConverterLocked(uint32_t now)
{
  // Low measured slip takes precedence. Pressure is a fallback when slip
  // is unavailable, since commanded apply pressure can precede lockup.
  if (converterSlip.fresh(now))
    return converterSlip.value <= 5.0f;
  return converterPressure.fresh(now) && converterPressure.value > 0.0f;
}

static void sendGmGear(double gear)
{
  twai_message_t frame{};
  frame.identifier = GmTransmissionStatus2;
  frame.data_length_code = 8;

  if (gear == 0)
  {
    frame.data[0] = frame.data[1] = parkFlag ? 0x0F : 0x0D;
    frame.data[3] = parkFlag ? 0x01 : 0x03;
  }
  else if (gear == -1)
  {
    frame.data[0] = frame.data[1] = 0x0E;
    frame.data[3] = 0x02;
    frame.data[6] = 0x02;
  }
  else if (gear > 0 && gear <= 255)
  {
    frame.data[0] = frame.data[1] = static_cast<byte>(gear);
    frame.data[3] = 0x04;
    frame.data[6] = 0x03;
    // Byte 0 bits 7:5 carry the GM TCC mode. Code 3 is locked, 0 is unlocked.
    if (gear <= 8 && isConverterLocked(millis()))
      frame.data[0] |= 0x60;
  }
  else if (gear > 255)
  {
    return;
  }
  // As in the Python helper, gear codes below -1 leave the payload zeroed.

  const esp_err_t result = enqueueGmFrame(frame);
  recordParameter(8, gear, frame.data, frame.data_length_code, result);
}

static void publishTransmissionStatus1(uint32_t now)
{
  static uint32_t lastTickUs = micros();
  if (!periodicTickDue(micros(), lastTickUs, GmShaftStatusIntervalUs))
    return;

  // Estimate actual shaft speed using the installed 8HP70 gearbox ratios.
  constexpr float forwardRatios[] = {4.714f, 3.143f, 2.106f, 1.667f, 1.285f, 1.0f, 0.839f, 0.667f};
  constexpr float reverseRatio = 3.317f;
  constexpr float maximumOutputRpm = 16383.75f;
  constexpr uint32_t gearSettleMs = 500;
  if (gearSettling && now - gearChangedAt >= gearSettleMs)
    gearSettling = false;
  const float gear = holleyGearSample.value;
  const bool gearFresh = holleyGearSample.fresh(now);
  const bool forward = gear >= 1 && gear <= 8;
  const bool parkOrNeutral = gearFresh && gear == 0;
  const float gearboxRatio = forward ? forwardRatios[static_cast<unsigned>(gear) - 1] :
                             gear == -1 ? reverseRatio : 0.0f;
  float outputRpm = 0.0f;
  bool speedValid = false;
  if (gearFresh)
  {
    if (parkOrNeutral)
      speedValid = true;
    else if (inputShaftSpeed.fresh(now) && gearboxRatio > 0.0f)
    {
      outputRpm = inputShaftSpeed.value / gearboxRatio;
      speedValid = outputRpm <= maximumOutputRpm;
    }
  }

  twai_message_t frame{};
  frame.identifier = GmTransmissionStatus1;
  frame.data_length_code = 8;
  // No standalone TCU shift flag is mapped. Hold the ratio invalid for
  // 500 ms after the engaged gear changes or is reacquired.
  const bool lockedInGear = gearFresh && forward && !gearSettling && isConverterLocked(now);
  if (lockedInGear)
  {
    const uint16_t counts = static_cast<uint16_t>(std::lround(gearboxRatio * 256.0f));
    frame.data[0] = static_cast<byte>((counts >> 8) & 0x7F);
    frame.data[1] = static_cast<byte>(counts);
  }
  else if (!parkOrNeutral)
    frame.data[0] = 0x80; // Bit 7 marks the torque ratio invalid.
  // Byte 2 carries shaft-speed validity and sensor presence. Bytes 3–4 hold quarter RPM counts.
  frame.data[2] = speedValid ? 0x40 : 0x80;
  if (speedValid)
  {
    const uint16_t counts = static_cast<uint16_t>(std::lround(outputRpm * 4.0f));
    frame.data[3] = static_cast<byte>(counts >> 8);
    frame.data[4] = static_cast<byte>(counts);
  }

  enqueueGmFrame(frame);
}

static void publishTransmissionStatus2(uint32_t now)
{
  static uint32_t lastPublish = 0;
  if (!holleyGearSample.fresh(now) || now - lastPublish < GmGearStatusIntervalMs)
    return;

  lastPublish = now;
  sendGmGear(holleyGearSample.value);
}

static void publishTransmissionTemperature(uint32_t now)
{
  static uint32_t lastPublish = 0;
  if (!transmissionTemperatureSeen || now - lastPublish < GmFluidTemperatureIntervalMs)
    return;

  lastPublish = now;
  twai_message_t frame{};
  frame.identifier = GmTransmissionStatus3;
  frame.data_length_code = 4;
  const bool valid = transmissionTemperature.fresh(now, 1500);
  frame.data[0] = valid ? 0x40 : 0xC0; // Sensor present, with bit 7 set if invalid.
  if (valid)
    frame.data[1] = static_cast<byte>(std::lround(transmissionTemperature.value + 40.0f));

  enqueueGmFrame(frame);
}

static void publishTransmissionDiagnostics(uint32_t now)
{
  static uint32_t lastPublish = 0;
  if (now - lastPublish < GmDiagnosticsIntervalMs)
    return;

  lastPublish = now;
  twai_message_t frame{};
  frame.identifier = GmTransmissionDiagnostics;
  frame.data_length_code = 7;
  // Set only the stock TCM source address. Zero fields report no DTC or trigger.
  frame.data[1] = 0x18;

  enqueueGmFrame(frame);
}

void publishGmTransmission(uint32_t now)
{
  publishTransmissionStatus1(now);
  publishTransmissionStatus2(now);
  publishTransmissionTemperature(now);
  publishTransmissionDiagnostics(now);
}
