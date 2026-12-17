#include "GatewayBluetooth.h"
#include <BLE.h>
#include <Preferences.h>
#include <atomic>
#include <cmath>
#include <esp_random.h>
#include "Dashboard.h"

namespace GatewayBluetooth
{
constexpr char ServiceId[] = "3c8a5101-5fa5-45e4-b031-cc64f3e6b4d9";
constexpr char TelemetryId[] = "3c8a5102-5fa5-45e4-b031-cc64f3e6b4d9";
static std::atomic<uint32_t> activePairingCode{0};

uint32_t pairingCode()
{
  return activePairingCode.load();
}

static uint32_t loadPairingCode()
{
  Preferences settings;
  if (!settings.begin("gateway-ble"))
    return 0;

  uint32_t code = settings.getUInt("passkey", 0);
  if (code < 100000 || code > 999999)
  {
    code = 100000 + esp_random() % 900000;
    if (settings.putUInt("passkey", code) != sizeof(code))
      return 0;
  }
  return code;
}

static float latest(const ParameterReading &reading, uint32_t now, uint32_t maxAgeMs)
{
  return reading.count && now - reading.updated <= maxAgeMs ? reading.value : NAN;
}

static void encode(uint8_t *bytes, float value, float scale, bool signedValue = false)
{
  const float scaled = std::round(value * scale);
  const bool valid = std::isfinite(scaled) && scaled >= (signedValue ? -32767.0f : 0.0f) &&
                     scaled <= (signedValue ? 32767.0f : 65534.0f);
  const uint16_t word = valid ? static_cast<uint16_t>(static_cast<int32_t>(scaled)) :
                                (signedValue ? 0x8000 : 0xFFFF);
  bytes[0] = static_cast<uint8_t>(word);
  bytes[1] = static_cast<uint8_t>(word >> 8);
}

static void encodeTelemetry(uint8_t (&packet)[20], const DashboardState &state, uint32_t now)
{
  const auto &r = state.readings;
  const auto telemetry = [&](unsigned index, uint32_t maxAge) {
    return r[index].result == DashboardSampleOk ? latest(r[index], now, maxAge) : NAN;
  };
  packet[0] = 1;
  packet[1] = 0;
  encode(packet + 2, latest(r[DashboardDistanceToEmpty], now, 1500), 10.0f);
  encode(packet + 4, telemetry(DashboardRollingMpg, 1500), 10.0f);
  encode(packet + 6, telemetry(DashboardInstantMpg, 1000), 10.0f);
  encode(packet + 8, latest(r[0], now, 1500), 10.0f);
  encode(packet + 10, telemetry(DashboardRpm, 500), 1.0f);
  const float left = latest(r[DashboardLeftFrontSpeed], now, 500);
  const float right = latest(r[DashboardRightFrontSpeed], now, 500);
  encode(packet + 12, (left + right) * 0.5f, 10.0f);
  encode(packet + 14, latest(r[DashboardEstimatedTorque], now, 500), 10.0f, true);
  encode(packet + 16, latest(r[DashboardEstimatedPower], now, 500), 10.0f);
  encode(packet + 18, latest(r[DashboardRearWheelSlip], now, 500), 10.0f);
}

static void updateTelemetry(BLECharacteristic &characteristic)
{
  DashboardState snapshot;
  portENTER_CRITICAL(&dashboardLock);
  snapshot = dashboard;
  portEXIT_CRITICAL(&dashboardLock);
  uint8_t packet[20];
  encodeTelemetry(packet, snapshot, millis());
  characteristic.setValue(packet, sizeof(packet));
}

void telemetryTask(void *)
{
  if (!BLE.begin("E38 Holley Gateway"))
  {
    Serial.println("Gateway Bluetooth initialization failed");
    vTaskDelete(nullptr);
    return;
  }

  const uint32_t code = loadPairingCode();
  if (!code)
  {
    Serial.println("Gateway Bluetooth pairing code storage failed");
    vTaskDelete(nullptr);
    return;
  }

  BLESecurity security = BLE.getSecurity();
  security.setIOCapability(BLEIOCapability::DisplayOnly);
  security.setAuthenticationMode(true, true, true); // Bonding, MITM protection, LE Secure Connections.
  security.setKeySize(16);
  security.setStaticPassKey(code);

  BLEServer server = BLE.createServer();
  BLEService service = server ? server.createService(ServiceId) : BLEService{};
  BLECharacteristic characteristic = service ? service.createCharacteristic(
      TelemetryId, BLEProperty::Read | BLEProperty::Notify, BLEPermission::ReadAuthenticated) : BLECharacteristic{};
  if (!characteristic || !server.start())
  {
    Serial.println("Gateway Bluetooth service initialization failed");
    vTaskDelete(nullptr);
    return;
  }

  server.onDisconnect([](BLEServer previous, const BLEConnInfo &, uint8_t) {
    previous.startAdvertising();
  });
  BLEAdvertising advertising = BLE.getAdvertising();
  advertising.addServiceUUID(ServiceId);
  // Seed the characteristic before an iPhone can connect and read it.
  updateTelemetry(characteristic);
  if (!advertising.start())
  {
    Serial.println("Gateway Bluetooth advertising failed");
    vTaskDelete(nullptr);
    return;
  }
  activePairingCode.store(code);

  for (;;)
  {
    vTaskDelay(pdMS_TO_TICKS(1000));
    updateTelemetry(characteristic);
    // The read permission alone does not protect a subscription on every BLE backend.
    for (const uint16_t handle : characteristic.getSubscribedConnections())
    {
      const BLEConnInfo peer = server.getConnInfo(handle);
      if (peer.isEncrypted() && peer.isAuthenticated())
        characteristic.notify(handle);
    }
  }
}
} // namespace GatewayBluetooth
