#include <Arduino.h>
#include <SPI.h>
#include <Preferences.h>
#include <driver/twai.h>
#include <mcp_can.h>
#include <cmath>
#include <cstring>
#include "Dashboard.h"
#include "GatewayBluetooth.h"
#include "RollingFuelEconomy.h"

// Raspberry Pi can0 -> CAN1 (GM), can1 -> CAN2 (Holley).
constexpr gpio_num_t Can1Rx = GPIO_NUM_6;
constexpr gpio_num_t Can1Tx = GPIO_NUM_7;
constexpr int Can2Cs = 10;
constexpr int Can2Sck = 12;
constexpr int Can2Mosi = 11;
constexpr int Can2Miso = 13;

// GM CAN1 frame IDs. Wheel frames carry two four-byte sensor records each.
constexpr uint32_t GmDrivenWheels = 0x0C1;
constexpr uint32_t GmNonDrivenWheels = 0x0C5;
// Silverado RWD calibration based on nominal tire circumference and one count per tooth.
constexpr float FrontWheelCountsPerMile = 34762.31f; // 55 counts/rev, nominal 275/55R20.
constexpr float RearWheelCountsPerMile = 20225.35f;  // 32 counts/rev, nominal 275/55R20.

constexpr uint32_t GmEngineStatus5 = 0x4D1;
constexpr uint32_t GmEngineStatus2 = 0x3D1;
constexpr uint32_t GmEngineStatus3 = 0x3F9;
constexpr uint32_t GmSteeringWheelAngle = 0x1E5;
constexpr uint32_t GmOutsideAir = 0x3F1;
constexpr uint32_t GmTransmissionStatus1 = 0x0F9;
constexpr uint32_t GmTransmissionStatus2 = 0x1F5;
constexpr uint32_t GmTransmissionStatus3 = 0x4C9;
constexpr uint32_t GmTransmissionDiagnostics = 0x77F;

// Holley broadcasts use the low 11 identifier bits for the sender serial.
constexpr unsigned long HolleyGear = 0x1E4FD000UL;
constexpr unsigned long HolleyPark = 0x1E52D000UL;
constexpr unsigned long HolleyMask = 0x1FFFF800UL;
// Holley CAN I/O destinations. The last digits select CAN Serial 1 or 2.
constexpr unsigned long HolleyFuelLevel = 0x1E202001UL;
constexpr unsigned long HolleyAcKick = 0x1E206001UL;
constexpr unsigned long HolleyAcPressure = 0x1E20A001UL;
constexpr unsigned long HolleyReducedPower = 0x1E20E001UL;
constexpr unsigned long HolleyOutsideAir = 0x1E212001UL;
constexpr unsigned long HolleySteeringWheelAngle = 0x1E216001UL; // CAN Serial 1, Input #6
constexpr unsigned long HolleyEstimatedTorque = 0x1E21A001UL; // CAN Serial 1, Input #7
constexpr unsigned long HolleyEstimatedPower = 0x1E21E001UL; // CAN Serial 1, Input #8
constexpr unsigned long HolleyLeftFrontSpeed = 0x1E202002UL;  // CAN Serial 2, Input #1
constexpr unsigned long HolleyRightFrontSpeed = 0x1E206002UL; // CAN Serial 2, Input #2
constexpr unsigned long HolleyLeftRearSpeed = 0x1E20A002UL;   // CAN Serial 2, Input #3
constexpr unsigned long HolleyRightRearSpeed = 0x1E20E002UL;  // CAN Serial 2, Input #4
constexpr unsigned long HolleyRearWheelSlip = 0x1E212002UL; // CAN Serial 2, Input #5, %
constexpr unsigned long HolleyRollingMpg = 0x1E216002UL;    // CAN Serial 2, Input #6, mpg
constexpr unsigned long HolleyDistanceToEmpty = 0x1E21A002UL; // CAN Serial 2, Input #7, miles
// Engine and TCU telemetry consumed by the gateway on CAN2.
constexpr unsigned long HolleyRpm = 0x1E005000UL;
constexpr unsigned long HolleyAfrAverage = 0x1E021000UL;
constexpr unsigned long HolleyFuelEconomy = 0x1E041000UL;
constexpr unsigned long HolleyFuelFlow = 0x1E045000UL;
constexpr unsigned long HolleyMap = 0x1E071000UL;
constexpr unsigned long HolleyMat = 0x1E079000UL;
constexpr unsigned long HolleyBaro = 0x1E081000UL;
constexpr unsigned long HolleyFlexFuel = 0x1E4AD000UL; // ECU's Input #2, ethanol %
constexpr unsigned long HolleyConverterSlip = 0x1E515000UL; // ECU Input #28, %
constexpr unsigned long HolleyInputShaftSpeed = 0x1E51D000UL; // ECU Input #30, rpm
constexpr unsigned long HolleyConverterPressure = 0x1E521000UL; // ECU Input #31, %
constexpr unsigned long HolleyTransmissionTemperature = 0x1E4F9000UL; // ECU Input #21, °C
constexpr unsigned long HolleyRxBank0Mask = 0x1FF1B800UL;
constexpr unsigned long HolleyRxBank1Mask = 0x1FFF3800UL;
constexpr unsigned HolleyReceiveBatchSize = 4;
constexpr unsigned long McpExtended = 0x80000000UL;
constexpr unsigned long McpRemote = 0x40000000UL;

SPIClass can2Spi(HSPI);
MCP_CAN can2(&can2Spi, Can2Cs);

bool gatewayReady = false;
bool parkFlag = true;
uint32_t can1TxFailures = 0;
uint32_t can2TxFailures = 0;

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

CanSample engineRpm, averageAfr, fuelFlow, manifoldPressure, barometricPressure, ethanolPercent;
CanSample fuelEconomy;
constexpr float GasolineSpecificGravity = 0.750f;
CanSample converterSlip, converterPressure, transmissionTemperature, holleyGearSample;
CanSample inputShaftSpeed;
CanSample gmFuelLevelPercent;
constexpr uint32_t GmFuelLevelMaxAgeMs = 1500;
CanSample gmAcIndicator, gmAcHighSideKpa;
CanSample gmSteeringAngle, gmSteeringRate;
uint32_t gearChangedAt = 0;
bool gearSettling = true;
bool transmissionTemperatureSeen = false;

struct HolleyTelemetryChannel
{
  unsigned long id;
  unsigned dashboardIndex;
  CanSample *sample; // Null for display-only telemetry.
  PowerPublicationState blockedState;
  float minimum;
  float maximum;
};

// Required channels are checked in this order when reporting a publish blocker.
constexpr HolleyTelemetryChannel holleyTelemetry[] = {
  {HolleyRpm, DashboardRpm, &engineRpm, PowerPublicationState::Rpm, 0, 20000},
  {HolleyAfrAverage, DashboardAfr, &averageAfr, PowerPublicationState::Afr, 2, 20},
  {HolleyFuelEconomy, DashboardInstantMpg, &fuelEconomy, PowerPublicationState::Waiting, 0, 99999},
  {HolleyFuelFlow, DashboardFuelFlow, &fuelFlow, PowerPublicationState::FuelFlow, 0, 2000},
  {HolleyMap, DashboardMap, &manifoldPressure, PowerPublicationState::Map, 0, 999},
  {HolleyBaro, DashboardBaro, &barometricPressure, PowerPublicationState::Baro, 0, 110},
  {HolleyFlexFuel, DashboardEthanol, &ethanolPercent, PowerPublicationState::Ethanol, 0, 100},
  {HolleyMat, DashboardChargeTemperature, nullptr, PowerPublicationState::Waiting, -40, 260},
  {HolleyConverterSlip, DashboardConverterSlip, &converterSlip, PowerPublicationState::Waiting, 0, 100},
  {HolleyConverterPressure, DashboardConverterPressure, &converterPressure, PowerPublicationState::Waiting, 0, 100},
  {HolleyTransmissionTemperature, DashboardTransmissionTemperature, &transmissionTemperature,
   PowerPublicationState::Waiting, -40, 215},
  {HolleyInputShaftSpeed, DashboardInputShaftSpeed, &inputShaftSpeed,
   PowerPublicationState::Waiting, 0, 20000}
};

// The MCP2515 shares each mask across a bank. Keep the sender serial open
// and minimize extra matches against the HP/Dominator V6 message list.
constexpr unsigned long holleyFilterIds[] = {
  HolleyRpm & HolleyRxBank0Mask,                  // RPM, AFR, fuel economy, fuel flow, Baro
  HolleyGear & HolleyRxBank0Mask,                 // Gear and transmission temperature
  HolleyMap & HolleyRxBank1Mask,                  // MAP and MAT
  HolleyFlexFuel & HolleyRxBank1Mask,             // Flex Fuel
  HolleyConverterSlip & HolleyRxBank1Mask,        // Converter slip and input shaft speed
  HolleyConverterPressure & HolleyRxBank1Mask     // Converter pressure and Park
};

constexpr bool holleyFilterAccepts(unsigned long id)
{
  for (unsigned i = 0; i < sizeof(holleyFilterIds) / sizeof(holleyFilterIds[0]); ++i)
  {
    const auto mask = i < 2 ? HolleyRxBank0Mask : HolleyRxBank1Mask;
    if ((id & mask) == holleyFilterIds[i])
      return true;
  }
  return false;
}

constexpr bool holleyFiltersCoverInputs()
{
  for (const auto &channel : holleyTelemetry)
    if (!holleyFilterAccepts(channel.id))
      return false;
  return holleyFilterAccepts(HolleyPark) && holleyFilterAccepts(HolleyGear);
}

static_assert(holleyFiltersCoverInputs(), "CAN2 filters must admit all gateway inputs");

bool setupCan2()
{
  can2Spi.begin(Can2Sck, Can2Miso, Can2Mosi, Can2Cs);
  if (can2.begin(MCP_STDEXT, CAN_1000KBPS, MCP_16MHZ) != CAN_OK)
    return false;

  if (can2.init_Mask(0, 1, HolleyRxBank0Mask) != CAN_OK ||
      can2.init_Mask(1, 1, HolleyRxBank1Mask) != CAN_OK)
    return false;

  for (byte filter = 0; filter < sizeof(holleyFilterIds) / sizeof(holleyFilterIds[0]); ++filter)
  {
    if (can2.init_Filt(filter, 1, holleyFilterIds[filter]) != CAN_OK)
      return false;
  }

  return can2.setMode(MCP_NORMAL) == CAN_OK;
}

// Limit transmit attempts per CAN ID. A newer value replaces a pending one.
constexpr uint32_t HolleyMinSendIntervalUs = 19000;
constexpr uint32_t HolleyEstimateIntervalMs = HolleyMinSendIntervalUs / 1000;
constexpr uint32_t FuelEconomyUpdateIntervalMs = 1000;
constexpr uint32_t HolleyFuelEconomySendIntervalUs = 100000;
constexpr uint32_t HolleyFuelEconomyRepeatTimeoutUs = 1500000;
constexpr uint32_t GmShaftStatusIntervalUs = 12500;
constexpr uint32_t GmGearStatusIntervalMs = 25;
constexpr uint32_t GmFluidTemperatureIntervalMs = 500;
constexpr uint32_t GmDiagnosticsIntervalMs = 1000;

struct HolleyOutput
{
  unsigned long id;
  unsigned dashboardIndex;
  // Zero means send once per queued update instead of repeating a fresh value.
  uint32_t repeatTimeoutUs;
  uint32_t sendIntervalUs = HolleyMinSendIntervalUs;
  float value;
  uint32_t updatedUs;
  uint32_t lastAttemptUs;
  bool attempted;
  bool pending;
};

HolleyOutput holleyOutputs[] = {
  {HolleyFuelLevel, 0, GmFuelLevelMaxAgeMs * 1000},
  {HolleyReducedPower, 1, 1500000},
  {HolleyAcKick, 2, 500000},
  {HolleyAcPressure, 3, 750000},
  {HolleyOutsideAir, 4, 750000},
  {HolleySteeringWheelAngle, 5, 500000},
  {HolleyEstimatedTorque, 11},
  {HolleyEstimatedPower, 12},
  {HolleyLeftFrontSpeed, DashboardLeftFrontSpeed},
  {HolleyRightFrontSpeed, DashboardRightFrontSpeed},
  {HolleyLeftRearSpeed, DashboardLeftRearSpeed},
  {HolleyRightRearSpeed, DashboardRightRearSpeed},
  {HolleyRearWheelSlip, DashboardRearWheelSlip},
  {HolleyRollingMpg, DashboardRollingMpgOutput, HolleyFuelEconomyRepeatTimeoutUs,
   HolleyFuelEconomySendIntervalUs},
  {HolleyDistanceToEmpty, DashboardDistanceToEmpty, HolleyFuelEconomyRepeatTimeoutUs,
   HolleyFuelEconomySendIntervalUs}
};

void queueHolleyFloat(unsigned long id, float value)
{
  for (HolleyOutput &output : holleyOutputs)
  {
    if (output.id == id)
    {
      output.value = value;
      if (output.repeatTimeoutUs)
        output.updatedUs = micros();
      output.pending = true;
      return;
    }
  }
}

bool serviceHolleyOutput()
{
  // Send at most one frame per loop so both receive paths get serviced
  // between transmit attempts, even when several channels become due.
  constexpr unsigned outputCount = sizeof(holleyOutputs) / sizeof(holleyOutputs[0]);
  static unsigned next = 0;
  for (unsigned scanned = 0; scanned < outputCount; ++scanned)
  {
    HolleyOutput &output = holleyOutputs[next];
    next = (next + 1) % outputCount;
    const uint32_t now = micros();
    if (!output.pending)
      continue;
    if (output.repeatTimeoutUs && now - output.updatedUs > output.repeatTimeoutUs)
    {
      output.pending = false;
      continue;
    }
    if (output.attempted && now - output.lastAttemptUs < output.sendIntervalUs)
      continue;
    if (output.id == HolleyDistanceToEmpty && !gmFuelLevelPercent.fresh(millis(), GmFuelLevelMaxAgeMs))
    {
      output.pending = false;
      continue;
    }

    const float value = output.value;
    output.pending = output.repeatTimeoutUs != 0;
    output.attempted = true;
    output.lastAttemptUs = now;
    static_assert(sizeof(float) == sizeof(uint32_t), "Holley needs 32-bit float");
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    byte data[] = {
      static_cast<byte>(bits >> 24),
      static_cast<byte>(bits >> 16),
      static_cast<byte>(bits >> 8),
      static_cast<byte>(bits)
    };
  
    const byte result = can2.sendMsgBuf(output.id, 1, sizeof(data), data);
    if (result != CAN_OK)
      ++can2TxFailures;
    portENTER_CRITICAL(&dashboardLock);
    switch (result)
    {
      case CAN_OK: ++dashboard.can2Ok; break;
      case CAN_SENDMSGTIMEOUT: ++dashboard.can2Pending; break;
      case CAN_GETTXBFTIMEOUT: ++dashboard.can2NoBuffer; break;
      default: ++dashboard.can2Other; break;
    }
    portEXIT_CRITICAL(&dashboardLock);
    recordParameter(output.dashboardIndex, value, data, sizeof(data), result);
    return true;
  }
  return false;
}

constexpr uint32_t WheelWindowUs = 250000;
constexpr uint32_t WheelSampleSpacingUs = 8000;
constexpr uint32_t WheelFrameTimeoutUs = 100000;
constexpr uint32_t RearSlipSourceTimeoutUs = 500000;
uint32_t lastGmWheelFrameUs = 0;
bool rearSlipSourceActive = true;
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

WheelSpeedWindow frontLeftWheel{HolleyLeftFrontSpeed, FrontWheelCountsPerMile};
WheelSpeedWindow frontRightWheel{HolleyRightFrontSpeed, FrontWheelCountsPerMile};
WheelSpeedWindow rearLeftWheel{HolleyLeftRearSpeed, RearWheelCountsPerMile};
WheelSpeedWindow rearRightWheel{HolleyRightRearSpeed, RearWheelCountsPerMile};

void resetWheelSpeed(WheelSpeedWindow &wheel);
void updateWheelSpeed(WheelSpeedWindow &wheel, const byte *packet, uint32_t now);
bool calculateWheelSpeed(WheelSpeedWindow &wheel, uint32_t now, float &mph);

void discardHolleyOutput(unsigned long id)
{
  for (HolleyOutput &output : holleyOutputs)
    if (output.id == id)
      output.pending = false;
}

void resetWheelSpeed(WheelSpeedWindow &wheel)
{
  wheel.size = 0;
  wheel.next = 0;
  discardHolleyOutput(wheel.outputId);
}

void updateWheelSpeed(WheelSpeedWindow &wheel, const byte *packet, uint32_t now)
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

bool calculateWheelSpeed(WheelSpeedWindow &wheel, uint32_t now, float &mph)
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

float calculateRearWheelSlip(float frontMph, float rearMph)
{
  if (rearMph <= frontMph)
    return 0.0f;

  // With no front-wheel motion the usual ratio is undefined. Use 100%
  // to report rear-wheel spin while the front axle is stopped.
  if (frontMph == 0.0f)
    return 100.0f;

  return (rearMph - frontMph) / frontMph * 100.0f;
}

// Keep the original schedule phase and skip missed ticks rather than bursting.
bool periodicTickDue(uint32_t now, uint32_t &lastTick, uint32_t interval)
{
  const uint32_t elapsed = now - lastTick;
  if (elapsed < interval)
    return false;

  lastTick += (elapsed / interval) * interval;
  return true;
}

RollingFuelEconomy rollingFuelEconomy;
portMUX_TYPE rollingMpgLock = portMUX_INITIALIZER_UNLOCKED;
uint32_t rollingMpgRevision = 0;
uint32_t rollingMpgSavedRevision = 0;
uint32_t rollingMpgSaveCount = 0;
bool rollingMpgRestored = false;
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

void translateGmFrame(const twai_message_t &frame)
{
  if (frame.extd || frame.rtr || frame.data_length_code > sizeof(frame.data))
    return;

  const auto &data = frame.data;
  const byte length = frame.data_length_code;
  switch (frame.identifier)
  {
    case GmDrivenWheels:
    case GmNonDrivenWheels:
      if (length == 8)
      {
        const uint32_t now = micros();
        lastGmWheelFrameUs = now;
        rearSlipSourceActive = true;
        if (frame.identifier == GmDrivenWheels)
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
      break;
    case GmEngineStatus5:
      if (length >= 6)
      {
        gmFuelLevelPercent = {data[5] * (100.0f / 255.0f), millis(), true};
        queueHolleyFloat(HolleyFuelLevel, gmFuelLevelPercent.value);
        queueHolleyFloat(HolleyReducedPower, (data[3] >> 7) & 1);
      }
      break;
    case GmEngineStatus2:
      if (length >= 5)
      {
        gmAcIndicator = {static_cast<float>((data[4] >> 5) & 1), millis(), true};
        queueHolleyFloat(HolleyAcKick, gmAcIndicator.value);
      }
      break;
    case GmEngineStatus3:
      if (length >= 8)
      {
        // GM byte 0 bit 1 marks the gauge-pressure sample invalid.
        gmAcHighSideKpa = {data[7] * 14.0f, millis(), (data[0] & 0x02) == 0};
        queueHolleyFloat(HolleyAcPressure, gmAcHighSideKpa.value / 6.895);
      }
      break;
    case GmSteeringWheelAngle:
      if (length >= 3 && !(data[0] & 0x80))
      {
        // GM sends a signed, big-endian 16-bit angle in sixteenths of a degree.
        int32_t angleRaw = (uint16_t(data[1]) << 8) | data[2];
        if (angleRaw >= 0x8000)
          angleRaw -= 0x10000;
        const float angle = angleRaw / 16.0f;
        const uint32_t now = millis();
        const uint32_t elapsedMs = now - gmSteeringAngle.receivedAt;
        if (!gmSteeringAngle.fresh(now))
        {
          gmSteeringAngle = {angle, now, true};
          gmSteeringRate.valid = false;
        }
        else if (elapsedMs != 0)
        {
          const float degreesPerSecond = std::fabs(angle - gmSteeringAngle.value) * 1000.0f / elapsedMs;
          gmSteeringRate = {degreesPerSecond, now, true};
          gmSteeringAngle = {angle, now, true};
        }
        queueHolleyFloat(HolleySteeringWheelAngle, angle);
      }
      else
      {
        gmSteeringAngle.valid = false;
        gmSteeringRate.valid = false;
      }
      break;
    case GmOutsideAir:
      if (length >= 8)
        queueHolleyFloat(HolleyOutsideAir, ((data[7] * 0.5 - 40) * 1.8) + 32);
      break;
  }
}

// GM transmission messages are queued without blocking the receive loop.
// Only a successful queue operation is reported as queued on the dashboard.
esp_err_t enqueueGmFrame(const twai_message_t &frame)
{
  const esp_err_t result = twai_transmit(&frame, 0);
  if (result != ESP_OK)
    ++can1TxFailures;
  return result;
}

bool isConverterLocked(uint32_t now)
{
  // Low measured slip takes precedence. Pressure is a fallback when slip
  // is unavailable, since commanded apply pressure can precede lockup.
  if (converterSlip.fresh(now))
    return converterSlip.value <= 5.0f;
  return converterPressure.fresh(now) && converterPressure.value > 0.0f;
}

void sendGmGear(double gear)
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

void publishTransmissionStatus1(uint32_t now)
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

void publishTransmissionStatus2(uint32_t now)
{
  static uint32_t lastPublish = 0;
  if (!holleyGearSample.fresh(now) || now - lastPublish < GmGearStatusIntervalMs)
    return;

  lastPublish = now;
  sendGmGear(holleyGearSample.value);
}

void publishTransmissionTemperature(uint32_t now)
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

void publishTransmissionDiagnostics(uint32_t now)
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

bool isHolleyStatusValid(byte status)
{
  // Accepted monitor states can change between frames. Reject 1–20 and 32.
  return (status == 0 || status > 20) && status != 32;
}

void recordHolleyTelemetry(unsigned long id, float value, const byte *data, byte length)
{
  for (const HolleyTelemetryChannel &channel : holleyTelemetry)
  {
    if (channel.id != id)
      continue;

    if (id == HolleyTransmissionTemperature && length == 8)
      transmissionTemperatureSeen = true;

    const bool finite = std::isfinite(value);
    DashboardSampleResult result = DashboardSampleOk;
    const bool bareInputSpeed = id == HolleyInputShaftSpeed && length == 4;
    if (length != 8 && !bareInputSpeed)
      result = DashboardBadLength;
    else if (length == 8 && !isHolleyStatusValid(data[7]))
      result = DashboardBadStatus;
    else if (!finite || value < channel.minimum || value > channel.maximum)
      result = DashboardBadValue;

    recordParameter(channel.dashboardIndex, finite ? value : 0.0f, data, length, result);
    if (channel.sample)
    {
      channel.sample->valid = result == DashboardSampleOk;
      if (channel.sample->valid)
      {
        channel.sample->value = value;
        channel.sample->receivedAt = millis();
        channel.sample->staleReported = false;
      }
    }
    return;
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

void setPowerPublicationState(PowerPublicationState state)
{
  static PowerPublicationState lastState = PowerPublicationState::Waiting;
  if (state == lastState)
    return;

  lastState = state;
  portENTER_CRITICAL(&dashboardLock);
  dashboard.powerPublication = state;
  portEXIT_CRITICAL(&dashboardLock);
}

PowerPublicationState checkPowerInputs(uint32_t now)
{
  // A fresh zero fuel-flow report makes AFR and fuel blend irrelevant.
  const bool fuelCut = fuelFlow.fresh(now) && fuelFlow.value == 0.0f;
  PowerPublicationState firstBlocked = PowerPublicationState::Sending;
  for (const HolleyTelemetryChannel &channel : holleyTelemetry)
  {
    if (channel.blockedState == PowerPublicationState::Waiting ||
        (fuelCut && (channel.sample == &averageAfr || channel.sample == &ethanolPercent)))
      continue;
    CanSample &sample = *channel.sample;
    if (sample.fresh(now))
      continue;
    if (firstBlocked == PowerPublicationState::Sending)
      firstBlocked = channel.blockedState;
    if (sample.valid && !sample.staleReported)
    {
      // Count each age-out once until another valid sample arrives.
      sample.staleReported = true;
      const unsigned index = static_cast<unsigned>(channel.blockedState) - 1;
      portENTER_CRITICAL(&dashboardLock);
      ++dashboard.powerStaleEvents[index];
      portEXIT_CRITICAL(&dashboardLock);
    }
  }
  if (firstBlocked != PowerPublicationState::Sending)
    return firstBlocked;
  if (engineRpm.value <= 0 || manifoldPressure.value <= 0 || barometricPressure.value <= 0)
    return PowerPublicationState::ZeroInput;
  return PowerPublicationState::Sending;
}

float estimateAcDriveHp(uint32_t now, float lowLoadScale, float rpm)
{
  if (lowLoadScale <= 0.0f || !gmAcIndicator.fresh(now) ||
      gmAcIndicator.value == 0.0f || !gmAcHighSideKpa.fresh(now, 750))
    return 0.0f;

  // SD7H15 chart: about 1.5 kW at 1,000 compressor RPM and a
  // 1,670 / 196 kPa gauge discharge / suction test point.
  constexpr float compressorToEngineSpeedRatio = 1.0f; // Crank pulley diameter / compressor pulley diameter.
  constexpr float referenceCompressorRpm = 1000.0f;
  constexpr float referenceDriveHp = 1.5f * 1.341022f;
  constexpr float assumedSuctionKpa = 196.0f;
  constexpr float referenceDischargeKpa = 1670.0f;

  const float pressureRiseKpa = std::fmax(0.0f, gmAcHighSideKpa.value - assumedSuctionKpa);
  const float pressureScale = pressureRiseKpa / (referenceDischargeKpa - assumedSuctionKpa);
  const float compressorSpeedScale = rpm * compressorToEngineSpeedRatio / referenceCompressorRpm;
  return referenceDriveHp * compressorSpeedScale * pressureScale * lowLoadScale;
}

float estimateSteeringDriveHp(uint32_t now, float lowLoadScale, float rpm)
{
  if (!gmSteeringRate.fresh(now) || lowLoadScale <= 0.0f)
    return 0.0f;

  constexpr float ratedPressurePsi = 850.0f;
  constexpr float ratedFlowGpm = 2.0f;
  constexpr float assumedPumpEfficiency = 0.60f;
  constexpr float engineRpmAtRatedFlow = 800.0f;
  constexpr float steeringRateAtRatedPressure = 180.0f;

  // Rotation rate approximates transient assist demand. Holding a steady
  // angle gives no information about how much pressure the rack needs.
  const float flowGpm = ratedFlowGpm * std::fmin(1.0f, rpm / engineRpmAtRatedFlow);
  const float pressurePsi = ratedPressurePsi *
                            std::fmin(1.0f, gmSteeringRate.value / steeringRateAtRatedPressure);
  return lowLoadScale * pressurePsi * flowGpm / (1714.0f * assumedPumpEfficiency);
}

float estimateAirflowLbPerMinute()
{
  if (fuelFlow.value == 0.0f)
    return 0.0f;

  constexpr float ethanolSg = 0.794f;
  constexpr float gasolineStoich = 14.7f;
  constexpr float ethanolStoich = 9.0f;

  // Flex Fuel reports a volume fraction. Stoichiometric AFR is mass-weighted.
  const float ethanolVolume = ethanolPercent.value / 100.0f;
  const float blendSg = GasolineSpecificGravity * (1.0f - ethanolVolume) + ethanolSg * ethanolVolume;
  const float ethanolMass = ethanolSg * ethanolVolume / blendSg;
  const float blendStoich = gasolineStoich * (1.0f - ethanolMass) + ethanolStoich * ethanolMass;
  // Holley AFR is on the gasoline scale and fuel flow is gasoline-referenced.
  const float lambda = averageAfr.value / gasolineStoich;
  const float correctedFuelFlow = fuelFlow.value * blendSg / GasolineSpecificGravity;
  return correctedFuelFlow * lambda * blendStoich / 60.0f;
}

void publishPowerEstimate(uint32_t now)
{
  static uint32_t lastPublish = 0;
  const PowerPublicationState state = checkPowerInputs(now);
  if (state != PowerPublicationState::Sending)
  {
    // Drop queued estimates if a source goes invalid before they are sent.
    discardHolleyOutput(HolleyEstimatedTorque);
    discardHolleyOutput(HolleyEstimatedPower);
    setPowerPublicationState(state);
    return;
  }
  if (now - lastPublish < HolleyEstimateIntervalMs)
    return;

  constexpr float hpPerLbMin = 10.5f;
  // 80 F inlet, 78% compression efficiency. MAT is measured after the rotors.
  constexpr float blowerCoefficient = 3.91631f;
  const float airflow = estimateAirflowLbPerMinute();
  // Subtract estimated Whipple drive power before converting crank HP to torque.
  const float pressureRatio = std::fmax(1.0f, manifoldPressure.value / barometricPressure.value);
  const float blowerHp = airflow * blowerCoefficient * (std::pow(pressureRatio, 0.286f) - 1.0f);
  // Approximate four-stroke gas exchange work as pressure difference × swept volume.
  // Each cycle spans two crank revolutions, so divide work by 4π for torque.
  constexpr float engineDisplacementM3 = 454.0f * 0.000016387064f;
  constexpr float lbFtPerNewtonMeter = 0.73756215f;
  constexpr float pumpingLbFtPerKpa = 1000.0f * engineDisplacementM3 * lbFtPerNewtonMeter / 12.5663706f;
  const float manifoldVacuumKpa = std::fmax(0.0f, barometricPressure.value - manifoldPressure.value);
  const float pumpingHp = (manifoldVacuumKpa * pumpingLbFtPerKpa) * engineRpm.value / 5252.0f;
  constexpr float fullAccessoryCorrectionVacuumKpa = 10.0f;
  const float lowLoadScale = std::fmin(1.0f, manifoldVacuumKpa / fullAccessoryCorrectionVacuumKpa);
  const float acDriveHp = estimateAcDriveHp(now, lowLoadScale, engineRpm.value);
  const float steeringDriveHp = estimateSteeringDriveHp(now, lowLoadScale, engineRpm.value);
  // Use a nominal belt load at idle and above, tapering below idle and near baro.
  constexpr float nominalAlternatorHp = 1.5f;
  constexpr float fullAlternatorLossRpm = 750.0f;
  const float alternatorDriveHp = nominalAlternatorHp * lowLoadScale *
                                  std::fmin(1.0f, engineRpm.value / fullAlternatorLossRpm);
  const float netEngineHp = airflow * hpPerLbMin - blowerHp - pumpingHp -
                            acDriveHp - steeringDriveHp - alternatorDriveHp;
  const float engineTorque = netEngineHp * 5252.0f / engineRpm.value;

  if (!std::isfinite(airflow) || !std::isfinite(netEngineHp) || !std::isfinite(engineTorque))
  {
    setPowerPublicationState(PowerPublicationState::InvalidEstimate);
    return;
  }

  lastPublish = now;
  recordParameter(DashboardAirflow, airflow, nullptr, 0, 0);
  queueHolleyFloat(HolleyEstimatedTorque, engineTorque);
  queueHolleyFloat(HolleyEstimatedPower, std::fmax(0.0f, netEngineHp));
  setPowerPublicationState(PowerPublicationState::Sending);
}

bool pollHolley()
{
  unsigned long rawId;
  byte length;
  // Fowler's receive overload uses the raw 4-bit DLC when copying.
  byte data[15];
  if (can2.readMsgBuf(&rawId, &length, data) != CAN_OK)
    return false;

  if ((rawId & (McpExtended | McpRemote)) != McpExtended)
    return true;

  // Strip the sender serial before decoding the big-endian IEEE-754 value.
  const unsigned long id = rawId & HolleyMask;
  const uint32_t bits = length >= 4 ?
      (uint32_t(data[0]) << 24) | (uint32_t(data[1]) << 16) |
      (uint32_t(data[2]) << 8) | uint32_t(data[3]) : 0;
  float value;
  memcpy(&value, &bits, sizeof(value));
  if (id != HolleyPark && id != HolleyGear)
  {
    recordHolleyTelemetry(id, value, data, length);
    return true;
  }
  if (length < 4 || length > 8 || !std::isfinite(value) ||
      (length == 8 && !isHolleyStatusValid(data[7])))
    return true;

  // Match the Python listener's rounding to two decimal places.
  const double rounded = std::nearbyint(double(value) * 100.0) / 100.0;
  recordParameter(id == HolleyPark ? 6 : 7, value, data, length, 0);
  if (id == HolleyPark)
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

  return true;
}

void setup()
{
  Serial.begin(115200);
  if (xTaskCreate(GatewayBluetooth::telemetryTask, "gateway-ble", 6144, nullptr, 1, nullptr) != pdPASS)
    Serial.println("Gateway Bluetooth task creation failed");
  restoreRollingMpg();
  if (xTaskCreate(rollingMpgSaveTask, "mpg-save", 4096, nullptr, 1, nullptr) != pdPASS)
    Serial.println("Rolling MPG save task creation failed");
  // HTTP runs separately so browser connections do not block CAN polling.
  if (xTaskCreate(dashboardTask, "dashboard", 8192, nullptr, 1, nullptr) != pdPASS)
    Serial.println("Dashboard task creation failed");
  if (!setupCan2())
  {
    Serial.println("CAN2 MCP2515 initialization failed");
    return;
  }

  twai_general_config_t config =
      TWAI_GENERAL_CONFIG_DEFAULT(Can1Tx, Can1Rx, TWAI_MODE_NORMAL);
  config.rx_queue_len = 64;
  config.tx_queue_len = 16;
  const twai_timing_config_t timing = TWAI_TIMING_CONFIG_500KBITS();
  const twai_filter_config_t filter = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  const esp_err_t installed = twai_driver_install(&config, &timing, &filter);
  if (installed != ESP_OK)
  {
    Serial.printf("CAN1 install failed: %s\n", esp_err_to_name(installed));
    return;
  }

  const esp_err_t started = twai_start();
  if (started != ESP_OK)
  {
    twai_driver_uninstall();
    Serial.printf("CAN1 start failed: %s\n", esp_err_to_name(started));
    return;
  }

  gatewayReady = true;
  portENTER_CRITICAL(&dashboardLock);
  dashboard.ready = true;
  portEXIT_CRITICAL(&dashboardLock);
  Serial.println("Gateway ready: CAN1 GM 500 kbps, CAN2 Holley 1 Mbps");
}

void countCan2ReceiveOverflows(uint32_t now)
{
  static uint32_t lastPoll = now;
  if (now - lastPoll < 10)
    return;
  lastPoll = now;

  const byte overflows = can2.getError() & (MCP_EFLG_RX0OVR | MCP_EFLG_RX1OVR);
  if (!overflows)
    return;

  // The library exposes EFLG reads but no clear operation. Clear only the
  // observed overflow bits so a later overflow can be counted again.
  can2Spi.beginTransaction(SPISettings(10000000, MSBFIRST, SPI_MODE0));
  digitalWrite(Can2Cs, LOW);
  can2Spi.transfer(MCP_BITMOD);
  can2Spi.transfer(MCP_EFLG);
  can2Spi.transfer(overflows);
  can2Spi.transfer(0);
  digitalWrite(Can2Cs, HIGH);
  can2Spi.endTransaction();

  portENTER_CRITICAL(&dashboardLock);
  dashboard.can2Rx0Overflows += (overflows & MCP_EFLG_RX0OVR) != 0;
  dashboard.can2Rx1Overflows += (overflows & MCP_EFLG_RX1OVR) != 0;
  portEXIT_CRITICAL(&dashboardLock);
}

void reportCanStatus(uint32_t now)
{
  static uint32_t lastReport = now;
  if (now - lastReport < 1000)
    return;

  lastReport = now;
  twai_status_info_t status{};
  twai_get_status_info(&status);
  const byte tec = can2.errorCountTX();
  const byte errors = can2.getError();
  portENTER_CRITICAL(&dashboardLock);
  dashboard.can1Failures = can1TxFailures;
  dashboard.can1Missed = status.rx_missed_count;
  dashboard.tec = tec;
  dashboard.errors = errors;
  portEXIT_CRITICAL(&dashboardLock);
  static uint32_t lastCan1Failures = 0;
  static uint32_t lastCan2Failures = 0;
  static uint32_t lastCan1Missed = 0;
  if (can1TxFailures != lastCan1Failures || can2TxFailures != lastCan2Failures ||
      status.rx_missed_count != lastCan1Missed)
  {
    Serial.printf("TX failures CAN1=%lu CAN2=%lu, CAN1 RX missed=%lu\n",
                  (unsigned long)can1TxFailures, (unsigned long)can2TxFailures,
                  (unsigned long)status.rx_missed_count);
    lastCan1Failures = can1TxFailures;
    lastCan2Failures = can2TxFailures;
    lastCan1Missed = status.rx_missed_count;
  }
}

void loop()
{
  if (!gatewayReady)
  {
    delay(1000);
    return;
  }

  // Drain queued Holley frames before a blocking send. Cap the batch so
  // sustained traffic still leaves a turn for GM receive and timed outputs.
  bool didWork = false;
  for (unsigned i = 0; i < HolleyReceiveBatchSize && pollHolley(); ++i)
    didWork = true;
  twai_message_t gmFrame;
  if (twai_receive(&gmFrame, 0) == ESP_OK)
  {
    translateGmFrame(gmFrame);
    didWork = true;
  }

  static uint32_t lastYield = millis();
  const uint32_t now = millis();
  publishPowerEstimate(now);
  updateRollingMpg(now);
  publishTransmissionStatus1(now);
  publishTransmissionStatus2(now);
  publishTransmissionTemperature(now);
  publishTransmissionDiagnostics(now);
  publishWheelSpeeds();
  if (serviceHolleyOutput())
    didWork = true;
  countCan2ReceiveOverflows(now);
  reportCanStatus(now);

  if (!didWork || now - lastYield >= 10)
  {
    lastYield = now;
    vTaskDelay(1);
  }
}
