#include "GatewayCan.h"
#include <SPI.h>
#include <mcp_can.h>
#include <cmath>
#include <cstring>
#include "Dashboard.h"
#include "GatewayCanIds.h"
#include "GatewaySignals.h"
#include "GatewayTiming.h"
#include "GatewayTransmission.h"
#include "GatewayTurboLamik.h"
#include "GatewayWheelSpeed.h"

// Raspberry Pi can0 -> CAN1 (GM), can1 -> CAN2 (Holley).
constexpr gpio_num_t Can1Rx = GPIO_NUM_6;
constexpr gpio_num_t Can1Tx = GPIO_NUM_7;
constexpr int Can2Cs = 10;
constexpr int Can2Sck = 12;
constexpr int Can2Mosi = 11;
constexpr int Can2Miso = 13;
constexpr unsigned long HolleyRxBank0Mask = 0x1FF2B800UL;
constexpr unsigned long HolleyRxBank1Mask = 0x1FFF3800UL;
constexpr unsigned HolleyReceiveBatchSize = 4;
constexpr unsigned long McpExtended = 0x80000000UL;
constexpr unsigned long McpRemote = 0x40000000UL;

SPIClass can2Spi(HSPI);
MCP_CAN can2(&can2Spi, Can2Cs);
static uint32_t can1TxFailures = 0;
static uint32_t can2TxFailures = 0;

CanSample engineRpm, averageAfr, fuelFlow, manifoldPressure, barometricPressure, ethanolPercent;
CanSample pedalPosition, engineCoolantF;
CanSample gmFuelLevelPercent, gmAcIndicator, gmAcHighSideKpa, gmSteeringRate;
CanSample gmBrakeInitialTravel;
static CanSample gmSteeringAngle, fuelEconomy;

bool setupCan1()
{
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
    return false;
  }

  const esp_err_t started = twai_start();
  if (started != ESP_OK)
  {
    twai_driver_uninstall();
    Serial.printf("CAN1 start failed: %s\n", esp_err_to_name(started));
    return false;
  }
  return true;
}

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
   PowerPublicationState::Waiting, 0, 20000},
  {HolleyPedalPosition, DashboardReadingCount, &pedalPosition, PowerPublicationState::Waiting, 0, 100},
  {HolleyEngineCoolant, DashboardReadingCount, &engineCoolantF, PowerPublicationState::Waiting, -40, 260}
};

// The MCP2515 shares each mask across a bank. Keep the sender serial open
// and minimize extra matches against the HP/Dominator V6 message list.
constexpr unsigned long holleyFilterIds[] = {
  HolleyRpm & HolleyRxBank0Mask,                  // RPM, fuel economy, fuel flow, Baro, PPS
  HolleyFlexFuel & HolleyRxBank0Mask,             // Flex Fuel, gear and transmission temperature
  HolleyAfrAverage & HolleyRxBank1Mask,          // Average AFR
  HolleyMap & HolleyRxBank1Mask,                  // MAP, MAT and coolant temperature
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

constexpr uint32_t HolleyFuelEconomySendIntervalUs = 100000;
constexpr uint32_t HolleyFuelEconomyRepeatTimeoutUs = 1500000;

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
   HolleyFuelEconomySendIntervalUs},
  {HolleyEstimatedTorqueNm, DashboardEstimatedTorqueNm}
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

static byte sendCan2Frame(unsigned long id, bool extended, byte length, byte *data)
{
  const byte result = can2.sendMsgBuf(id, extended, length, data);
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
  return result;
}

bool serviceHolleyOutput()
{
  // Send at most one frame per loop so both receive paths get serviced
  // between transmit attempts, even when several channels become due.
  constexpr unsigned outputCount = sizeof(holleyOutputs) / sizeof(holleyOutputs[0]);
  constexpr unsigned slotCount = outputCount + GatewayTurboLamik::FrameCount;
  static unsigned next = 0;
  for (unsigned scanned = 0; scanned < slotCount; ++scanned)
  {
    const unsigned slot = next;
    next = (next + 1) % slotCount;
    const uint32_t now = micros();
    if (slot >= outputCount)
    {
      const unsigned index = slot - outputCount;
      byte data[8]{};
      if (!GatewayTurboLamik::prepareFrame(index, now, data))
        continue;
      const byte result = sendCan2Frame(GatewayTurboLamik::BaseRxId + index, false, sizeof(data), data);
      if (index == 1)
        recordParameter(DashboardTurboLamikBrakeOutput, (data[5] & GatewayTurboLamik::BrakePedalActive) != 0,
                        data, sizeof(data), result);
      return true;
    }

    HolleyOutput &output = holleyOutputs[slot];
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

    const byte result = sendCan2Frame(output.id, true, sizeof(data), data);
    recordParameter(output.dashboardIndex, value, data, sizeof(data), result);
    return true;
  }
  return false;
}

void discardHolleyOutput(unsigned long id)
{
  for (HolleyOutput &output : holleyOutputs)
    if (output.id == id)
      output.pending = false;
}

static void recordGmBrake(unsigned dashboardIndex, const byte *data, byte length,
                          unsigned byteIndex, byte appliedMask, byte invalidMask,
                          CanSample *sample = nullptr)
{
  if (length <= byteIndex)
  {
    if (sample)
      sample->valid = false;
    recordParameter(dashboardIndex, 0, data, length, DashboardBadLength);
    return;
  }

  const byte flags = data[byteIndex];
  const float applied = (flags & appliedMask) != 0;
  const bool valid = (flags & invalidMask) == 0;
  if (sample)
    *sample = {applied, millis(), valid};
  recordParameter(dashboardIndex, applied, data, length, valid ? DashboardSampleOk : DashboardBadStatus);
}

static void translateGmFrame(const twai_message_t &frame)
{
  if (frame.extd || frame.rtr || frame.data_length_code > sizeof(frame.data))
    return;

  const auto &data = frame.data;
  const byte length = frame.data_length_code;
  switch (frame.identifier)
  {
    case GmBrakeApplyStatus:
      recordGmBrake(DashboardGmBrakeInitialTravel, data, length, 0, 0x02, 0x01, &gmBrakeInitialTravel);
      break;
    case GmChassisStatus1:
      recordGmBrake(DashboardGmBrakePressureDetected, data, length, 0, 0x40, 0x80);
      break;
    case GmEngineStatus1:
      recordGmBrake(DashboardGmBrakeEcmDiscrete, data, length, 5, 0x01, 0x02);
      break;
    case GmDrivenWheels:
    case GmNonDrivenWheels:
      if (length == 8)
        recordGmWheelCounts(frame.identifier == GmDrivenWheels, data);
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

static bool isHolleyStatusValid(byte status)
{
  // Accepted monitor states can change between frames. Reject 1–20 and 32.
  return (status == 0 || status > 20) && status != 32;
}

static void recordHolleyTelemetry(unsigned long id, float value, const byte *data, byte length)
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

    if (channel.dashboardIndex < DashboardReadingCount)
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

static bool pollHolley()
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
  recordHolleyTransmissionState(id == HolleyPark, rounded);

  return true;
}

bool serviceCanReceive()
{
  // Cap the Holley batch before a potentially blocking send. Always give GM a turn.
  bool didWork = false;
  for (unsigned i = 0; i < HolleyReceiveBatchSize && pollHolley(); ++i)
    didWork = true;

  twai_message_t gmFrame;
  if (twai_receive(&gmFrame, 0) == ESP_OK)
  {
    translateGmFrame(gmFrame);
    didWork = true;
  }
  return didWork;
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
