#include "GatewayPower.h"
#include <cmath>
#include "Dashboard.h"
#include "GatewayCan.h"
#include "GatewayCanIds.h"
#include "GatewaySignals.h"
#include "GatewayTiming.h"

constexpr uint32_t HolleyEstimateIntervalMs = HolleyMinSendIntervalUs / 1000;
CanSample estimatedEngineTorqueNm;

static void setPowerPublicationState(PowerPublicationState state)
{
  static PowerPublicationState lastState = PowerPublicationState::Waiting;
  if (state == lastState)
    return;

  lastState = state;
  portENTER_CRITICAL(&dashboardLock);
  dashboard.powerPublication = state;
  portEXIT_CRITICAL(&dashboardLock);
}

static float estimateAcDriveHp(uint32_t now, float lowLoadScale, float rpm)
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

static float estimateSteeringDriveHp(uint32_t now, float lowLoadScale, float rpm)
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

static float estimateAirflowLbPerMinute()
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
    discardHolleyOutput(HolleyEstimatedTorqueNm);
    discardHolleyOutput(HolleyEstimatedPower);
    estimatedEngineTorqueNm.valid = false;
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
    estimatedEngineTorqueNm.valid = false;
    setPowerPublicationState(PowerPublicationState::InvalidEstimate);
    return;
  }

  lastPublish = now;
  recordParameter(DashboardAirflow, airflow, nullptr, 0, 0);
  queueHolleyFloat(HolleyEstimatedTorque, engineTorque);
  queueHolleyFloat(HolleyEstimatedPower, std::fmax(0.0f, netEngineHp));
  // Use the same signed torque estimate for both unit systems.
  const float engineTorqueNm = engineTorque / lbFtPerNewtonMeter;
  if (std::isfinite(engineTorqueNm))
  {
    estimatedEngineTorqueNm = {engineTorqueNm, now, true};
    queueHolleyFloat(HolleyEstimatedTorqueNm, engineTorqueNm);
  }
  else
  {
    estimatedEngineTorqueNm.valid = false;
    discardHolleyOutput(HolleyEstimatedTorqueNm);
  }
  setPowerPublicationState(PowerPublicationState::Sending);
}
