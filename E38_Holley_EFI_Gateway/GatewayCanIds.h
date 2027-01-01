#pragma once
#include <cstdint>

// GM CAN1 frame IDs. Wheel frames carry two four-byte sensor records each.
constexpr uint32_t GmDrivenWheels = 0x0C1;
constexpr uint32_t GmNonDrivenWheels = 0x0C5;
constexpr uint32_t GmEngineStatus5 = 0x4D1;
constexpr uint32_t GmEngineStatus1 = 0x0C9;
constexpr uint32_t GmBrakeApplyStatus = 0x0F1;
constexpr uint32_t GmChassisStatus1 = 0x1E9;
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
constexpr unsigned long HolleyEstimatedTorqueNm = 0x1E21E002UL; // CAN Serial 2, Input #8, N·m
// Engine and TCU telemetry consumed by the gateway on CAN2.
constexpr unsigned long HolleyRpm = 0x1E005000UL;
constexpr unsigned long HolleyPedalPosition = 0x1E091000UL;
constexpr unsigned long HolleyEngineCoolant = 0x1E07D000UL;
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
