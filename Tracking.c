#include "Tracking.h"
#include "Motor.h"
#include "ti_msp_dl_config.h"

/*
 * Yabo 8-channel grayscale module.
 *
 * Wiring used by this project:
 *   AD0 -> PA24, AD1 -> PA26, AD2 -> PA27, OUT -> PA25.
 *
 * The module is read through a 3-bit channel selector plus one digital OUT pin.
 * LQ_Tracking_Value keeps the same 0..100 normalized format used by the
 * navigation code: 100 means this channel currently sees the line.
 */
unsigned char LQ_Tracking_Value[TRACKING_CHANNEL_COUNT] = {0};
volatile int16_t Tracking_Error = 0;
volatile int16_t Tracking_Correction = 0;
volatile uint8_t Tracking_LineDetected = 0;

static int16_t Tracking_LastError = 0;
static int16_t Tracking_LastControlError = 0;

static void Tracking_ShortDelay(void)
{
    /* Yabo reference code waits after changing AD0/AD1/AD2 before reading OUT. */
    delay_cycles(CPUCLK_FREQ / 20000U);
}

static int16_t Tracking_LimitSpeed(int32_t speed)
{
    if (speed > MOTOR_SPEED_MAX) {
        return MOTOR_SPEED_MAX;
    }
    if (speed < -MOTOR_SPEED_MAX) {
        return -MOTOR_SPEED_MAX;
    }
    return (int16_t)speed;
}

static void Tracking_WritePin(uint32_t pin, unsigned char level)
{
    if (level != 0U) {
        DL_GPIO_setPins(TRACKING_SEL_PORT, pin);
    } else {
        DL_GPIO_clearPins(TRACKING_SEL_PORT, pin);
    }
}

static uint8_t Tracking_ReadOutRaw(void)
{
    return (DL_GPIO_readPins(TRACKING_SEL_PORT, TRACKING_SEL_OUT_PIN) != 0U) ? 1U : 0U;
}

static uint8_t Tracking_RawIsLine(uint8_t raw)
{
    return (raw == TRACKING_LINE_ACTIVE_LEVEL) ? 1U : 0U;
}

static uint16_t Tracking_GetLineStrength(uint8_t index)
{
    return (LQ_Tracking_Value[index] >= TRACKING_LINE_THRESHOLD) ?
        LQ_Tracking_Value[index] : 0U;
}

void Tracking_Init(void)
{
    Tracking_IO_Set(0, 0, 0);
}

void Tracking_Adc_Init(void)
{
    /* Kept for compatibility with older code paths; Yabo OUT is digital GPIO. */
    Tracking_Init();
}

void Tracking_IO_Set(unsigned char ad2, unsigned char ad1, unsigned char ad0)
{
    Tracking_WritePin(TRACKING_SEL_AD0_PIN, ad0);
    Tracking_WritePin(TRACKING_SEL_AD1_PIN, ad1);
    Tracking_WritePin(TRACKING_SEL_AD2_PIN, ad2);
    Tracking_ShortDelay();
}

uint16_t Tracking_Adc_once(void)
{
    /* Kept for compatibility; returns the raw digital OUT level, 0 or 1. */
    return Tracking_ReadOutRaw();
}

unsigned int Tracking_Value_once(unsigned char ch)
{
    uint8_t channel;
    uint8_t activeCount = 0;
    const uint8_t sampleCount = 3U;

    if ((ch < 1U) || (ch > TRACKING_CHANNEL_COUNT)) {
        return 0;
    }

    channel = (uint8_t)(ch - 1U);
    Tracking_IO_Set((channel >> 2) & 0x01U,
                    (channel >> 1) & 0x01U,
                    (channel >> 0) & 0x01U);

    for (uint8_t i = 0; i < sampleCount; i++) {
        if (Tracking_RawIsLine(Tracking_ReadOutRaw()) != 0U) {
            activeCount++;
        }
        Tracking_ShortDelay();
    }

    return (activeCount >= 2U) ? TRACKING_VALUE_MAX : 0U;
}

void Tracking_Value_Acquire(void)
{
    for (uint8_t i = 0; i < TRACKING_CHANNEL_COUNT; i++) {
        LQ_Tracking_Value[i] = (unsigned char)Tracking_Value_once(i + 1U);
    }
}

int16_t Tracking_CalcError(void)
{
    static const int16_t weight[TRACKING_CHANNEL_COUNT] = {
        -3500, -2500, -1500, -500, 500, 1500, 2500, 3500
    };
    uint16_t total = 0;
    int32_t weightedSum = 0;

    for (uint8_t i = 0; i < TRACKING_CHANNEL_COUNT; i++) {
        uint16_t strength = Tracking_GetLineStrength(i);
        total += strength;
        weightedSum += (int32_t)strength * weight[i];
    }

    if (total == 0U) {
        Tracking_LineDetected = 0;
        Tracking_Error = Tracking_LastError;
        return Tracking_Error;
    }

    Tracking_LineDetected = 1;
    Tracking_Error = (int16_t)(weightedSum / total);
    Tracking_LastError = Tracking_Error;

    return Tracking_Error;
}

void Tracking_LineFollowStep(void)
{
    int16_t error;
    int16_t derivative;
    int32_t correction;
    int16_t leftSpeed;
    int16_t rightSpeed;

    Tracking_Value_Acquire();
    error = Tracking_CalcError();

    if (Tracking_LineDetected == 0U) {
        Tracking_Correction = 0;
        Motor_Stop();
        return;
    }

    derivative = error - Tracking_LastControlError;
    Tracking_LastControlError = error;

    correction = ((int32_t)error * TRACKING_KP_NUM) / TRACKING_KP_DEN;
    correction += ((int32_t)derivative * TRACKING_KD_NUM) / TRACKING_KD_DEN;

    Tracking_Correction = Tracking_LimitSpeed(correction);

    leftSpeed = Tracking_LimitSpeed((int32_t)TRACKING_BASE_SPEED + Tracking_Correction);
    rightSpeed = Tracking_LimitSpeed((int32_t)TRACKING_BASE_SPEED - Tracking_Correction);

    Motor_SetSpeed(leftSpeed, rightSpeed);
}
