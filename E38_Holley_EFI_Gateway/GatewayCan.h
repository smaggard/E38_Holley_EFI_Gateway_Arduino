#pragma once
#include <Arduino.h>
#include <driver/twai.h>

enum class PowerPublicationState : byte;

bool setupCan1();
bool setupCan2();
bool serviceCanReceive();
bool serviceHolleyOutput();
void countCan2ReceiveOverflows(uint32_t now);
void reportCanStatus(uint32_t now);

// These operations only run on the firmware loop, which owns both CAN controllers.
esp_err_t enqueueGmFrame(const twai_message_t &frame);
void queueHolleyFloat(unsigned long id, float value);
void discardHolleyOutput(unsigned long id);
PowerPublicationState checkPowerInputs(uint32_t now);
