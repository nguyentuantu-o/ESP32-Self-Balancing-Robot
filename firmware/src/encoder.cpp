
#include <Arduino.h>
#include "config.h"
#include "encoder.h"

// Bien dem encoder
volatile int32_t leftCount = 0;
volatile int32_t rightCount = 0;

// ===== POSITION LOOP TUNING =====
// Adjust these gains to tune wheel-position holding.
static constexpr float POSITION_KP = 0.1f;      // deg/count
static constexpr float POSITION_KI = 0.0000004f;  // deg/(count*s)
static constexpr float POSITION_KD = 1.0f; // deg/(count/s)
static constexpr float MAX_POSITION_TILT = 0.5f; // degrees
static constexpr float POSITION_INTEGRAL_LIMIT = 50000.0f;

static int32_t previousPosition = 0;
static float positionIntegral = 0.0f;

// Bao ve bien dem giua ISR va loop
portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;

// ===== MOTOR TRAI =====
void IRAM_ATTR leftEncoderISR() {
    bool b = digitalRead(ENCODER_A_B);

    portENTER_CRITICAL_ISR(&encoderMux);

    if (b == HIGH) {
        leftCount--;
    } else {
        leftCount++;
    } // Tang hoac giam bien dem encoder trai tuong ung voi trang thai cua chan B

    portEXIT_CRITICAL_ISR(&encoderMux);
}

// ===== MOTOR PHAI =====
void IRAM_ATTR rightEncoderISR() {
    bool b = digitalRead(ENCODER_B_B);

    portENTER_CRITICAL_ISR(&encoderMux);

    if (b == HIGH) {
        rightCount++;
    } else {
        rightCount--;
    }

    portEXIT_CRITICAL_ISR(&encoderMux);
}

// ===== INITIALIZE =====
void encoderInit() {
    pinMode(ENCODER_A_A, INPUT_PULLUP);
    pinMode(ENCODER_A_B, INPUT_PULLUP);

    pinMode(ENCODER_B_A, INPUT_PULLUP);
    pinMode(ENCODER_B_B, INPUT_PULLUP);

    attachInterrupt(
        digitalPinToInterrupt(ENCODER_A_A),
        leftEncoderISR,
        RISING
    );

    attachInterrupt(
        digitalPinToInterrupt(ENCODER_B_A),
        rightEncoderISR,
        RISING
    );
}

// ===== READ COUNTS =====
int32_t getLeftCount() {
    portENTER_CRITICAL(&encoderMux);
    int32_t count = leftCount;
    portEXIT_CRITICAL(&encoderMux);

    return count;
}

int32_t getRightCount() {
    portENTER_CRITICAL(&encoderMux);
    int32_t count = rightCount;
    portEXIT_CRITICAL(&encoderMux);

    return count;
}

// ===== RESET =====
void resetEncoder() {
    portENTER_CRITICAL(&encoderMux);
    leftCount = 0;
    rightCount = 0;
    portEXIT_CRITICAL(&encoderMux);
}
constexpr float CPR = 700.0f;

float calculateRPM(int32_t deltaCount, float dt) {
    if (dt <= 0.0f) {
        return 0.0f;
    }

    return deltaCount * 60.0f / (CPR * dt);
}

void resetPositionController() {
    previousPosition = 0;
    positionIntegral = 0.0f;
}

PositionControlData updatePositionController(float dt) {
    const int64_t countSum = (int64_t)getLeftCount() + getRightCount();
    const int32_t position = (int32_t)(countSum / 2);

    if (dt <= 0.0f) {
        return {position, 0.0f, 0.0f};
    }

    const float velocity = (position - previousPosition) / dt;
    previousPosition = position;

    // Sign convention validated on this robot: positive travel needs positive
    // position correction. The velocity term uses the tuned sign below.
    const float positionError = -static_cast<float>(position);
    positionIntegral = constrain(
        positionIntegral + positionError * dt,
        -POSITION_INTEGRAL_LIMIT,
        POSITION_INTEGRAL_LIMIT
    );

    const float correction = constrain(
        -(POSITION_KP * positionError
            + POSITION_KI * positionIntegral
            - POSITION_KD * velocity),
        -MAX_POSITION_TILT,
        MAX_POSITION_TILT
    );

    return {position, velocity, correction};
}
