
#pragma once
#include <stdint.h>

void webTuneInit();
void webTuneHandle();
void setControlTelemetry(int32_t position, float velocity,
                         float correction, float roll,
                         float target, float output, bool enabled);
