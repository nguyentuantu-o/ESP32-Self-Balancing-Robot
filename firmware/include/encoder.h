
#pragma once
#include <Arduino.h>

void encoderInit();

int32_t getLeftCount();
int32_t getRightCount();

void resetEncoder();

float calculateRPM(int32_t deltaCount, float dt);

struct PositionControlData {
    int32_t position;
    float velocity;
    float correction;
};

void resetPositionController();
PositionControlData updatePositionController(float dt);
