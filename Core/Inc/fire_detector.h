/**
 * @file    fire_detector.h
 * @brief   Portable, HAL-independent fire detection state machine.
 *
 * Implements 12-bit ADC fault validation, linear physical-unit scaling,
 * independent 3-sample consecutive debounce for smoke and temperature,
 * fault-priority handling, and latched alarm reset logic.
 */

#ifndef FIRE_DETECTOR_H
#define FIRE_DETECTOR_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Maximum 12-bit ADC raw value (2^12 - 1). */
#define FIRE_DETECTOR_ADC_MAX               (4095U)

/** Lower inclusive ADC validity bound (below this indicates open/disconnected sensor). */
#define FIRE_DETECTOR_ADC_MIN_VALID         (50U)

/** Upper inclusive ADC validity bound (above this indicates short-to-VCC/invalid sensor). */
#define FIRE_DETECTOR_ADC_MAX_VALID         (4050U)

/** Full-scale linear smoke percentage at FIRE_DETECTOR_ADC_MAX. */
#define FIRE_DETECTOR_SMOKE_MAX_PCT         (100.0f)

/** Full-scale linear temperature in degrees Celsius at FIRE_DETECTOR_ADC_MAX. */
#define FIRE_DETECTOR_TEMP_MAX_C            (100.0f)

/** Smoke alarm threshold in percent (inclusive). */
#define FIRE_DETECTOR_SMOKE_THRESHOLD_PCT   (40.0f)

/** Temperature alarm threshold in degrees Celsius (inclusive). */
#define FIRE_DETECTOR_TEMP_THRESHOLD_C      (55.0f)

/** Number of consecutive 1-second samples required to trigger an alarm. */
#define FIRE_DETECTOR_DEBOUNCE_SAMPLES      (3U)

/**
 * @brief Explicit operating states of the fire detection system.
 */
typedef enum
{
    SYS_STATE_NORMAL = 0, /**< Sensors valid, no latched alarm active. */
    SYS_STATE_ALARM  = 1, /**< Threshold exceeded for 3 consecutive ticks (latched). */
    SYS_STATE_FAULT  = 2  /**< One or both ADC readings out of [50, 4050] range. */
} SystemState_t;

/**
 * @brief Caller-allocated state container for a fire detector instance.
 */
typedef struct
{
    SystemState_t state;                 /**< Current system state. */
    uint16_t      raw_smoke_adc;         /**< Latest raw 12-bit smoke ADC reading. */
    uint16_t      raw_temp_adc;          /**< Latest raw 12-bit temperature ADC reading. */
    float         smoke_pct;             /**< Latest scaled smoke percentage [0.0, 100.0]. */
    float         temp_c;                /**< Latest scaled temperature in degC [0.0, 100.0]. */
    uint8_t       smoke_violation_count; /**< Consecutive smoke threshold violations [0, 3]. */
    uint8_t       temp_violation_count;  /**< Consecutive temperature threshold violations [0, 3]. */
    bool          smoke_fault;           /**< True if latest smoke ADC sample is out of bounds. */
    bool          temp_fault;            /**< True if latest temp ADC sample is out of bounds. */
} FireDetector_t;

/**
 * @brief  Initialize a FireDetector_t instance to a clean SYS_STATE_NORMAL state.
 * @param  det Pointer to caller-allocated detector struct (ignored if NULL).
 */
void FireDetector_Init(FireDetector_t *det);

/**
 * @brief  Check whether a 12-bit raw ADC reading is within valid operating bounds.
 * @param  raw_adc Raw 12-bit ADC sample.
 * @return true if raw_adc is within [50, 4050], false otherwise.
 */
bool FireDetector_IsAdcValid(uint16_t raw_adc);

/**
 * @brief  Convert a 12-bit raw ADC sample to linear smoke percentage [0.0, 100.0].
 * @param  raw_adc Raw 12-bit ADC sample (clamped to 4095).
 * @return Scaled smoke concentration in percent.
 */
float FireDetector_AdcToSmokePct(uint16_t raw_adc);

/**
 * @brief  Convert a 12-bit raw ADC sample to linear temperature [0.0, 100.0] degC.
 * @param  raw_adc Raw 12-bit ADC sample (clamped to 4095).
 * @return Scaled temperature in degrees Celsius.
 */
float FireDetector_AdcToTempC(uint16_t raw_adc);

/**
 * @brief  Evaluate one 1-second sample and update the deterministic state machine.
 *
 * Transition priority:
 * 1. If either ADC reading is < 50 or > 4050, immediately enter SYS_STATE_FAULT
 *    and clear both consecutive violation counters.
 * 2. When both ADC readings return inside [50, 4050], auto-recover from
 *    SYS_STATE_FAULT to SYS_STATE_NORMAL before evaluating thresholds.
 * 3. Independently increment or reset smoke (>= 40.0%) and temp (>= 55.0C)
 *    consecutive counters. Enter SYS_STATE_ALARM when either reaches 3.
 * 4. In SYS_STATE_ALARM, clear to SYS_STATE_NORMAL only when reset_pressed is
 *    true and both smoke and temperature are currently below threshold.
 *
 * @param  det           Pointer to caller-allocated detector struct.
 * @param  raw_smoke_adc Raw 12-bit smoke ADC reading.
 * @param  raw_temp_adc  Raw 12-bit temperature ADC reading.
 * @param  reset_pressed True if external reset button is asserted for this tick.
 * @return Updated SystemState_t (returns SYS_STATE_FAULT if det is NULL).
 */
SystemState_t FireDetector_Update(FireDetector_t *det,
                                  uint16_t raw_smoke_adc,
                                  uint16_t raw_temp_adc,
                                  bool reset_pressed);

/**
 * @brief  Return a human-readable string label for a SystemState_t value.
 * @param  state System state enum value.
 * @return Null-terminated static string ("NORMAL", "ALARM", "FAULT", or "UNKNOWN").
 */
const char *FireDetector_StateToString(SystemState_t state);

#ifdef __cplusplus
}
#endif

#endif /* FIRE_DETECTOR_H */
