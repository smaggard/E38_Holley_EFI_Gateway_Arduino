#pragma once

namespace GatewayFirmware
{
// Bump this version before exporting a release binary.
#define GATEWAY_FIRMWARE_VERSION "1.0.10"

struct AppDescription
{
  char marker[16];
  char version[24];
  char build[24];
};

// Espressif places this immediately after the standard app descriptor.
const AppDescription Info __attribute__((section(".rodata_custom_desc"), used, aligned(4))) = {
  "E38HOLLEY-FW-V1", GATEWAY_FIRMWARE_VERSION, __DATE__ " " __TIME__
};

#undef GATEWAY_FIRMWARE_VERSION
} // namespace GatewayFirmware
