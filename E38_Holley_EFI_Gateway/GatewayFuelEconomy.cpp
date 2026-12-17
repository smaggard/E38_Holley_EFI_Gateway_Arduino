#include "GatewayFuelEconomy.h"
#include <Arduino.h>
#include <Preferences.h>
#include <cmath>
#include "Dashboard.h"
#include "GatewayCan.h"
#include "GatewayCanIds.h"
#include "GatewaySignals.h"
#include "GatewayTiming.h"
#include "GatewayWheelSpeed.h"
#include "RollingFuelEconomy.h"

constexpr uint32_t FuelEconomyUpdateIntervalMs = 1000;

static RollingFuelEconomy rollingFuelEconomy;
static portMUX_TYPE rollingMpgLock = portMUX_INITIALIZER_UNLOCKED;
static uint32_t rollingMpgRevision = 0;
static uint32_t rollingMpgSavedRevision = 0;
static uint32_t rollingMpgSaveCount = 0;
static bool rollingMpgRestored = false;
constexpr char RollingMpgNamespace[] = "rolling-mpg";
constexpr char RollingMpgKey[] = "window";

void sampleRollingMpg(uint32_t now, bool frontValid, float frontMph)
{
  static uint32_t previousTick = now;
  static bool previousValid = false;
  const uint32_t elapsed = now - previousTick;
  previousTick = now;
  const bool valid = frontValid && fuelFlow.fresh(millis());
  const bool integrate = valid && previousValid && elapsed <= WheelFrameTimeoutUs;
  previousValid = valid;
  if (!integrate || (frontMph == 0.0f && fuelFlow.value == 0.0f))
    return;

  const double hours = elapsed / 3600000000.0;
  // Holley flow is gasoline-referenced lb/h. Converting its mass to blend
  // mass and dividing by blend density would cancel the density correction.
  constexpr double poundsPerGallon = GasolineSpecificGravity * 8.3454;
  portENTER_CRITICAL(&rollingMpgLock);
  rollingFuelEconomy.add(frontMph * hours, fuelFlow.value * hours / poundsPerGallon);
  ++rollingMpgRevision;
  portEXIT_CRITICAL(&rollingMpgLock);
}

void restoreRollingMpg()
{
  Preferences settings;
  RollingFuelEconomy saved;
  if (settings.begin(RollingMpgNamespace, true) &&
      settings.getBytesLength(RollingMpgKey) == sizeof(saved) &&
      settings.getBytes(RollingMpgKey, &saved, sizeof(saved)) == sizeof(saved) &&
      rollingFuelEconomy.restore(saved))
  {
    if (saved.format != RollingFuelEconomy::Format)
      ++rollingMpgRevision;
    rollingMpgRestored = true;
  }
}

void rollingMpgSaveTask(void *)
{
  for (;;)
  {
    vTaskDelay(pdMS_TO_TICKS(60000));
    RollingFuelEconomy snapshot;
    portENTER_CRITICAL(&rollingMpgLock);
    const uint32_t revision = rollingMpgRevision;
    const bool dirty = revision != rollingMpgSavedRevision;
    if (dirty)
      snapshot = rollingFuelEconomy;
    portEXIT_CRITICAL(&rollingMpgLock);
    if (!dirty)
      continue;

    Preferences settings;
    if (settings.begin(RollingMpgNamespace, false) &&
        settings.putBytes(RollingMpgKey, &snapshot, sizeof(snapshot)) == sizeof(snapshot))
    {
      portENTER_CRITICAL(&rollingMpgLock);
      rollingMpgSavedRevision = revision;
      ++rollingMpgSaveCount;
      portEXIT_CRITICAL(&rollingMpgLock);
    }
  }
}

void updateRollingMpg(uint32_t now)
{
  static uint32_t lastTick = now;
  if (!periodicTickDue(now, lastTick, FuelEconomyUpdateIntervalMs))
    return;
  double miles, gallons;
  rollingFuelEconomy.totals(miles, gallons);
  const float mpg = gallons > 0.0 ? miles / gallons : 0.0f;
  const bool valid = miles >= RollingFuelEconomy::MinimumMiles && mpg > 0.0f && std::isfinite(mpg);
  recordParameter(DashboardRollingMpg, valid ? mpg : 0.0f, nullptr, 0,
                  valid ? DashboardSampleOk : DashboardNoSamples);
  if (valid)
    queueHolleyFloat(HolleyRollingMpg, mpg);
  else
    discardHolleyOutput(HolleyRollingMpg);

  if (valid && gmFuelLevelPercent.fresh(now, GmFuelLevelMaxAgeMs))
  {
    constexpr float tankGallons = 26.0f;
    constexpr float reserveMiles = 20.0f;
    const float gallonsRemaining = gmFuelLevelPercent.value * (tankGallons / 100.0f);
    const float rangeMiles = std::fmax(0.0f, gallonsRemaining * mpg - reserveMiles);
    if (std::isfinite(rangeMiles))
      queueHolleyFloat(HolleyDistanceToEmpty, rangeMiles);
    else
      discardHolleyOutput(HolleyDistanceToEmpty);
  }
  else
    discardHolleyOutput(HolleyDistanceToEmpty);

  portENTER_CRITICAL(&rollingMpgLock);
  const bool saved = rollingMpgRevision == rollingMpgSavedRevision;
  const uint32_t saveCount = rollingMpgSaveCount;
  portEXIT_CRITICAL(&rollingMpgLock);

  portENTER_CRITICAL(&dashboardLock);
  dashboard.rollingMpg = {miles, gallons, saveCount, saved, rollingMpgRestored};
  portEXIT_CRITICAL(&dashboardLock);
}
