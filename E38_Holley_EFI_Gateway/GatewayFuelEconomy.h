#pragma once
#include <cstdint>

void sampleRollingMpg(uint32_t now, bool frontValid, float frontMph);
void restoreRollingMpg();
void rollingMpgSaveTask(void *);
void updateRollingMpg(uint32_t now);
