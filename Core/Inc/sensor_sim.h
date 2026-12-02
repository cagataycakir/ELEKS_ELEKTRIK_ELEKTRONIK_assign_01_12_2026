/**
 * @file    sensor_sim.h
 * @brief   Deterministic, HAL-independent simulated sensor sequence provider.
 *
 * Supplies scripted 12-bit ADC readings for smoke and temperature plus
 * simulated reset button assertions to exercise all state-machine paths on
 * both STM32 hardware (when USE_SIMULATED_SENSORS == 1) and native host tests.
 */

#ifndef SENSOR_SIM_H
#define SENSOR_SIM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief One 1-second simulated input frame.
 */
typedef struct
{
    uint16_t    raw_smoke_adc; /**< Simulated 12-bit smoke ADC value. */
    uint16_t    raw_temp_adc;  /**< Simulated 12-bit temperature ADC value. */
    bool        reset_pressed; /**< Simulated external reset button assertion. */
    const char *label;         /**< Short description of the scenario step. */
} SensorSimSample_t;

/**
 * @brief Caller-allocated iterator state for the simulated sensor sequence.
 */
typedef struct
{
    size_t index; /**< Index of the next sample to emit. */
} SensorSim_t;

/**
 * @brief  Initialize a SensorSim_t iterator to the start of the scenario table.
 * @param  sim Pointer to caller-allocated simulator struct (ignored if NULL).
 */
void SensorSim_Init(SensorSim_t *sim);

/**
 * @brief  Return the total number of scripted samples in one simulation cycle.
 * @return Number of samples in the static scenario table.
 */
size_t SensorSim_GetLength(void);

/**
 * @brief  Fetch the next simulated sample and advance the iterator (wraps around).
 * @param  sim Pointer to caller-allocated simulator struct.
 * @param  out Pointer to caller-allocated output sample struct.
 * @return true if a sample was written to out, false if sim or out is NULL.
 */
bool SensorSim_NextSample(SensorSim_t *sim, SensorSimSample_t *out);

#ifdef __cplusplus
}
#endif

#endif /* SENSOR_SIM_H */
