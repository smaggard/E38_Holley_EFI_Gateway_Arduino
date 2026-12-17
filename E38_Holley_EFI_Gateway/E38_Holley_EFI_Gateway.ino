#include <Arduino.h>
#include "Dashboard.h"
#include "GatewayBluetooth.h"
#include "GatewayCan.h"
#include "GatewayFuelEconomy.h"
#include "GatewayPower.h"
#include "GatewayTransmission.h"
#include "GatewayWheelSpeed.h"

static bool gatewayReady = false;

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

  if (!setupCan1())
    return;

  gatewayReady = true;
  portENTER_CRITICAL(&dashboardLock);
  dashboard.ready = true;
  portEXIT_CRITICAL(&dashboardLock);
  Serial.println("Gateway ready: CAN1 GM 500 kbps, CAN2 Holley 1 Mbps");
}

void loop()
{
  if (!gatewayReady)
  {
    delay(1000);
    return;
  }

  bool didWork = serviceCanReceive();

  static uint32_t lastYield = millis();
  const uint32_t now = millis();
  publishPowerEstimate(now);
  updateRollingMpg(now);
  publishGmTransmission(now);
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
