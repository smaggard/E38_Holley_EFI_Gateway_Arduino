#include "GatewayWheelSpeed.h"
#include "GatewayCan.h"
#include "GatewayCanIds.h"
#include "GatewayFuelEconomy.h"
#include "GatewayTiming.h"

// Silverado RWD calibration based on nominal tire circumference and one count per tooth.
constexpr float FrontWheelCountsPerMile = 34762.31f; // 55 counts/rev, nominal 275/55R20.
constexpr float RearWheelCountsPerMile = 20225.35f;  // 32 counts/rev, nominal 275/55R20.

constexpr uint32_t WheelWindowUs = 250000;
constexpr uint32_t WheelSampleSpacingUs = 8000;
constexpr uint32_t RearSlipSourceTimeoutUs = 500000;
static uint32_t lastGmWheelFrameUs = 0;
static bool rearSlipSourceActive = true;
// Retain at least 250 ms even when frames arrive at the minimum sample spacing.
constexpr unsigned WheelHistorySize = WheelWindowUs / WheelSampleSpacingUs + 3;

struct WheelSpeedSample
{
  uint32_t timeUs;
  uint32_t totalCounts;
};

struct WheelSpeedWindow
{
  unsigned long outputId;
  float countsPerMile;
  WheelSpeedSample history[WheelHistorySize];
  WheelSpeedSample latest;
  uint16_t previousCount;
  unsigned next;
  unsigned size;
};

static WheelSpeedWindow frontLeftWheel{HolleyLeftFrontSpeed, FrontWheelCountsPerMile};
static WheelSpeedWindow frontRightWheel{HolleyRightFrontSpeed, FrontWheelCountsPerMile};
static WheelSpeedWindow rearLeftWheel{HolleyLeftRearSpeed, RearWheelCountsPerMile};
static WheelSpeedWindow rearRightWheel{HolleyRightRearSpeed, RearWheelCountsPerMile};

static void resetWheelSpeed(WheelSpeedWindow &wheel)
{
  wheel.size = 0;
  wheel.next = 0;
  discardHolleyOutput(wheel.outputId);
}

static void updateWheelSpeed(WheelSpeedWindow &wheel, const byte *packet, uint32_t now)
{
  if (wheel.countsPerMile <= 0.0f)
    return;

  // GM byte 0 bit 3 is reset and bit 2 indicates invalid data.
  if (packet[0] & 0x0C)
  {
    resetWheelSpeed(wheel);
    return;
  }

  if (wheel.size && now - wheel.latest.timeUs > WheelFrameTimeoutUs)
    resetWheelSpeed(wheel);

  const uint16_t count = ((packet[0] & 0x03) << 8) | packet[1];
  if (wheel.size == 0)
    wheel.latest.totalCounts = 0;
  else
    wheel.latest.totalCounts += (count + 1024 - wheel.previousCount) & 0x03FF;
  wheel.previousCount = count;
  wheel.latest.timeUs = now;

  const unsigned newest = (wheel.next + WheelHistorySize - 1) % WheelHistorySize;
  if (wheel.size == 0 || now - wheel.history[newest].timeUs >= WheelSampleSpacingUs)
  {
    wheel.history[wheel.next] = wheel.latest;
    wheel.next = (wheel.next + 1) % WheelHistorySize;
    if (wheel.size < WheelHistorySize)
      ++wheel.size;
  }
}

static bool calculateWheelSpeed(WheelSpeedWindow &wheel, uint32_t now, float &mph)
{
  if (wheel.size == 0)
    return false;
  if (now - wheel.latest.timeUs > WheelFrameTimeoutUs)
  {
    resetWheelSpeed(wheel);
    return false;
  }

  WheelSpeedSample newer = wheel.latest;
  for (unsigned offset = 1; offset <= wheel.size; ++offset)
  {
    const WheelSpeedSample &older = wheel.history[(wheel.next + WheelHistorySize - offset) % WheelHistorySize];
    const uint32_t olderAge = wheel.latest.timeUs - older.timeUs;
    if (olderAge >= WheelWindowUs)
    {
      // Interpolate the cumulative count at the start of the rolling window.
      const uint32_t newerAge = wheel.latest.timeUs - newer.timeUs;
      const float fraction = float(olderAge - WheelWindowUs) / (olderAge - newerAge);
      const float counts = float(wheel.latest.totalCounts - older.totalCounts) -
                           fraction * (newer.totalCounts - older.totalCounts);
      constexpr float windowHours = WheelWindowUs / 3600000000.0f;
      mph = counts / (wheel.countsPerMile * windowHours);
      return true;
    }
    newer = older;
  }
  return false;
}

static float calculateRearWheelSlip(float frontMph, float rearMph)
{
  if (rearMph <= frontMph)
    return 0.0f;

  // With no front-wheel motion the usual ratio is undefined. Use 100%
  // to report rear-wheel spin while the front axle is stopped.
  if (frontMph == 0.0f)
    return 100.0f;

  return (rearMph - frontMph) / frontMph * 100.0f;
}

void recordGmWheelCounts(bool driven, const byte *data)
{
  const uint32_t now = micros();
  lastGmWheelFrameUs = now;
  rearSlipSourceActive = true;
  if (driven)
  {
    updateWheelSpeed(rearLeftWheel, data, now);
    updateWheelSpeed(rearRightWheel, data + 4, now);
  }
  else
  {
    updateWheelSpeed(frontLeftWheel, data, now);
    updateWheelSpeed(frontRightWheel, data + 4, now);
  }
}

void publishWheelSpeeds()
{
  static uint32_t lastTickUs = micros();
  const uint32_t now = micros();
  if (rearSlipSourceActive && now - lastGmWheelFrameUs >= RearSlipSourceTimeoutUs)
  {
    // Latch the timeout until the next wheel frame, including across micros() rollover.
    rearSlipSourceActive = false;
    discardHolleyOutput(HolleyRearWheelSlip);
  }
  if (!periodicTickDue(now, lastTickUs, HolleyMinSendIntervalUs))
    return;

  WheelSpeedWindow *const wheels[] = {&frontLeftWheel, &frontRightWheel, &rearLeftWheel, &rearRightWheel};
  float mph[4]{};
  bool allValid = true;
  bool frontValid = true;
  for (unsigned i = 0; i < 4; ++i)
  {
    if (calculateWheelSpeed(*wheels[i], now, mph[i]))
      queueHolleyFloat(wheels[i]->outputId, mph[i]);
    else
    {
      allValid = false;
      if (i < 2)
        frontValid = false;
    }
  }

  const float frontMph = (mph[0] + mph[1]) * 0.5f;
  sampleRollingMpg(now, frontValid, frontMph);

  if (!rearSlipSourceActive)
    return;

  const float rearMph = (mph[2] + mph[3]) * 0.5f;
  // Publish zero while wheel data is incomplete or the windows are rebuilding.
  const float slipPercent = allValid ? calculateRearWheelSlip(frontMph, rearMph) : 0.0f;
  queueHolleyFloat(HolleyRearWheelSlip, slipPercent);
}
