/**
 * @file    fire_detector.c
 * @brief   Implementation of the portable fire detection state machine.
 */

#include "fire_detector.h"

/**
 * @brief  Clamp a raw ADC reading to the 12-bit maximum (4095).
 * @param  raw_adc Raw ADC sample.
 * @return Clamped value in [0, FIRE_DETECTOR_ADC_MAX].
 */
static uint16_t FireDetector_ClampAdc(uint16_t raw_adc)
{
    if (raw_adc > FIRE_DETECTOR_ADC_MAX)
    {
        return FIRE_DETECTOR_ADC_MAX;
    }
    return raw_adc;
}

/**
 * @brief  Update a single consecutive violation counter.
 * @param  counter   Pointer to the counter to update.
 * @param  exceeded  True if current sample meets or exceeds alarm threshold.
 */
static void FireDetector_UpdateCounter(uint8_t *counter, bool exceeded)
{
    if (exceeded)
    {
        if (*counter < FIRE_DETECTOR_DEBOUNCE_SAMPLES)
        {
            (*counter)++;
        }
    }
    else
    {
        *counter = 0U;
    }
}

void FireDetector_Init(FireDetector_t *det)
{
    if (det == NULL)
    {
        return;
    }

    det->state                 = SYS_STATE_NORMAL;
    det->raw_smoke_adc         = 0U;
    det->raw_temp_adc          = 0U;
    det->smoke_pct             = 0.0f;
    det->temp_c                = 0.0f;
    det->smoke_violation_count = 0U;
    det->temp_violation_count  = 0U;
    det->smoke_fault           = false;
    det->temp_fault            = false;
}

bool FireDetector_IsAdcValid(uint16_t raw_adc)
{
    return (raw_adc >= FIRE_DETECTOR_ADC_MIN_VALID) &&
           (raw_adc <= FIRE_DETECTOR_ADC_MAX_VALID);
}

float FireDetector_AdcToSmokePct(uint16_t raw_adc)
{
    uint16_t clamped = FireDetector_ClampAdc(raw_adc);
    return ((float)clamped * FIRE_DETECTOR_SMOKE_MAX_PCT) / (float)FIRE_DETECTOR_ADC_MAX;
}

float FireDetector_AdcToTempC(uint16_t raw_adc)
{
    uint16_t clamped = FireDetector_ClampAdc(raw_adc);
    return ((float)clamped * FIRE_DETECTOR_TEMP_MAX_C) / (float)FIRE_DETECTOR_ADC_MAX;
}

SystemState_t FireDetector_Update(FireDetector_t *det,
                                  uint16_t raw_smoke_adc,
                                  uint16_t raw_temp_adc,
                                  bool reset_pressed)
{
    bool smoke_high = false;
    bool temp_high  = false;

    if (det == NULL)
    {
        return SYS_STATE_FAULT;
    }

    det->raw_smoke_adc = raw_smoke_adc;
    det->raw_temp_adc  = raw_temp_adc;
    det->smoke_pct     = FireDetector_AdcToSmokePct(raw_smoke_adc);
    det->temp_c        = FireDetector_AdcToTempC(raw_temp_adc);
    det->smoke_fault   = !FireDetector_IsAdcValid(raw_smoke_adc);
    det->temp_fault    = !FireDetector_IsAdcValid(raw_temp_adc);

    /* Priority 1: Sensor disconnection or out-of-range fault overrides all states. */
    if (det->smoke_fault || det->temp_fault)
    {
        det->state                 = SYS_STATE_FAULT;
        det->smoke_violation_count = 0U;
        det->temp_violation_count  = 0U;
        return det->state;
    }

    /* Auto-recover from FAULT once both channels return inside valid bounds. */
    if (det->state == SYS_STATE_FAULT)
    {
        det->state = SYS_STATE_NORMAL;
    }

    /* Priority 2: Independent threshold evaluation and 3-sample debounce. */
    smoke_high = (det->smoke_pct >= FIRE_DETECTOR_SMOKE_THRESHOLD_PCT);
    temp_high  = (det->temp_c >= FIRE_DETECTOR_TEMP_THRESHOLD_C);

    FireDetector_UpdateCounter(&det->smoke_violation_count, smoke_high);
    FireDetector_UpdateCounter(&det->temp_violation_count, temp_high);

    if (det->state == SYS_STATE_ALARM)
    {
        /* Latched alarm clears only when reset is pressed and conditions are safe. */
        if (reset_pressed && !smoke_high && !temp_high)
        {
            det->state                 = SYS_STATE_NORMAL;
            det->smoke_violation_count = 0U;
            det->temp_violation_count  = 0U;
        }
    }
    else
    {
        if ((det->smoke_violation_count >= FIRE_DETECTOR_DEBOUNCE_SAMPLES) ||
            (det->temp_violation_count >= FIRE_DETECTOR_DEBOUNCE_SAMPLES))
        {
            det->state = SYS_STATE_ALARM;
        }
    }

    return det->state;
}

const char *FireDetector_StateToString(SystemState_t state)
{
    switch (state)
    {
        case SYS_STATE_NORMAL:
            return "NORMAL";
        case SYS_STATE_ALARM:
            return "ALARM";
        case SYS_STATE_FAULT:
            return "FAULT";
        default:
            return "UNKNOWN";
    }
}
