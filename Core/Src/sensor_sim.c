/**
 * @file    sensor_sim.c
 * @brief   Scripted 1-second sensor simulation covering normal, debounce,
 *          alarm, latched reset, and fault/recovery scenarios.
 */

#include "sensor_sim.h"

/**
 * Scripted 1-second ADC samples (12-bit scale, 0..4095):
 *   Smoke >= 40.0%  -> raw >= 1638
 *   Temp  >= 55.0C  -> raw >= 2253
 *   Fault bounds    -> raw < 50 or raw > 4050
 */
static const SensorSimSample_t kSimSequence[] = {
    /* 0..2: Normal baseline (~12.2% smoke, ~24.4C temp) */
    {  500U, 1000U, false, "Normal baseline 1" },
    {  520U, 1010U, false, "Normal baseline 2" },
    {  510U, 1005U, false, "Normal baseline 3" },

    /* 3..5: Transient 2-tick smoke spike (must NOT trigger alarm) */
    { 1800U, 1020U, false, "Transient smoke spike 1/3" },
    { 1850U, 1025U, false, "Transient smoke spike 2/3" },
    {  600U, 1015U, false, "Spike cleared -> counter reset" },

    /* 6..8: Sustained smoke >= 40% for 3 consecutive ticks -> ALARM */
    { 1700U, 1100U, false, "Smoke violation 1/3" },
    { 1750U, 1120U, false, "Smoke violation 2/3" },
    { 1800U, 1150U, false, "Smoke violation 3/3 -> ALARM" },

    /* 9..11: Latched alarm reset behavior */
    { 1750U, 1150U, true,  "Reset pressed while smoke active -> stays ALARM" },
    {  600U, 1050U, false, "Smoke cleared, no reset -> alarm stays latched" },
    {  600U, 1050U, true,  "Reset pressed while clear -> NORMAL" },

    /* 12..14: Sustained temp >= 55C for 3 consecutive ticks -> ALARM */
    {  550U, 2300U, false, "Temp violation 1/3" },
    {  560U, 2350U, false, "Temp violation 2/3" },
    {  570U, 2400U, false, "Temp violation 3/3 -> ALARM" },

    /* 15..18: Sensor fault priority (open & short) and auto-recovery */
    {   10U, 2400U, false, "Smoke sensor open (<50) -> FAULT" },
    {  500U, 4080U, false, "Temp sensor short (>4050) -> FAULT" },
    {  500U, 1000U, false, "Sensors restored -> auto-recover NORMAL" },
    {  500U, 1000U, false, "Normal steady state" }
};

void SensorSim_Init(SensorSim_t *sim)
{
    if (sim == NULL)
    {
        return;
    }

    sim->index = 0U;
}

size_t SensorSim_GetLength(void)
{
    return sizeof(kSimSequence) / sizeof(kSimSequence[0]);
}

bool SensorSim_NextSample(SensorSim_t *sim, SensorSimSample_t *out)
{
    size_t seq_len = SensorSim_GetLength();

    if ((sim == NULL) || (out == NULL) || (seq_len == 0U))
    {
        return false;
    }

    *out = kSimSequence[sim->index];
    sim->index = (sim->index + 1U) % seq_len;
    return true;
}
