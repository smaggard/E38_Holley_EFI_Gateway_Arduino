#pragma once
#include <Arduino.h>

// Connect directly from a phone or laptop. Change these before uploading.
constexpr char DashboardSsid[] = "E38-Holley-Gateway";
constexpr char DashboardPassword[] = "E38_H0ll3Y"; // Factory default for unconfigured devices.

struct ParameterReading
{
  float value = 0;
  uint32_t updated = 0;
  uint32_t count = 0;
  int result = 0;
  byte length = 0;
  byte data[8]{};
};

// These indices also match the order of labels in the embedded page.
enum DashboardPowerReading
{
  DashboardChargeTemperature = 9,
  DashboardAirflow,
  DashboardEstimatedTorque,
  DashboardEstimatedPower,
  DashboardRpm,
  DashboardAfr,
  DashboardFuelFlow,
  DashboardMap,
  DashboardBaro,
  DashboardEthanol,
  DashboardConverterSlip,
  DashboardConverterPressure,
  DashboardTransmissionTemperature,
  DashboardInputShaftSpeed,
  DashboardLeftFrontSpeed,
  DashboardRightFrontSpeed,
  DashboardLeftRearSpeed,
  DashboardRightRearSpeed,
  DashboardRearWheelSlip,
  DashboardInstantMpg,
  DashboardRollingMpg,
  DashboardRollingMpgOutput,
  DashboardDistanceToEmpty,
  DashboardEstimatedTorqueNm,
  DashboardGmBrakeInitialTravel,
  DashboardGmBrakePressureDetected,
  DashboardGmBrakeEcmDiscrete,
  DashboardTurboLamikBrakeOutput,
  DashboardReadingCount
};

enum DashboardSampleResult
{
  DashboardSampleOk,
  DashboardBadLength,
  DashboardBadStatus,
  DashboardBadValue,
  DashboardNoSamples
};

enum class PowerPublicationState : byte
{
  Waiting, Rpm, Afr, FuelFlow, Map, Baro, Ethanol, ZeroInput, InvalidEstimate, Sending
};
constexpr unsigned PowerInputCount = static_cast<unsigned>(PowerPublicationState::ZeroInput) - 1;

struct RollingMpgStatus
{
  double miles = 0;
  double gallons = 0;
  uint32_t saves = 0;
  bool saved = false;
  bool restored = false;
};

// The CAN loop writes readings. The HTTP task serves a snapshot under dashboardLock.
struct DashboardState
{
  ParameterReading readings[DashboardReadingCount];
  bool ready = false;
  PowerPublicationState powerPublication = PowerPublicationState::Waiting;
  uint32_t powerStaleEvents[PowerInputCount] = {};
  RollingMpgStatus rollingMpg;
  uint32_t can2Ok = 0;
  uint32_t can2Pending = 0;
  uint32_t can2NoBuffer = 0;
  uint32_t can2Other = 0;
  uint32_t can2Rx0Overflows = 0;
  uint32_t can2Rx1Overflows = 0;
  uint32_t can1Failures = 0;
  uint32_t can1Missed = 0;
  byte tec = 0;
  byte errors = 0;
};

extern DashboardState dashboard;
extern portMUX_TYPE dashboardLock;

void recordParameter(unsigned index, float value, const byte *data, byte length, int result);
void dashboardTask(void *);
