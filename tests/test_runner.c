/**
 * @file    test_runner.c
 * @brief   Native host unit tests and scripted simulation runner for the
 *          portable fire_detector and sensor_sim modules.
 *
 * Build & run from workspace root:
 *   gcc -Wall -Wextra -Werror -Iimplementation/Core/Inc \
 *       implementation/Core/Src/fire_detector.c \
 *       implementation/Core/Src/sensor_sim.c \
 *       implementation/tests/test_runner.c -o /tmp/sim_test && /tmp/sim_test
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "fire_detector.h"
#include "sensor_sim.h"

static int g_tests_run    = 0;
static int g_tests_failed = 0;

#define ASSERT_TRUE(expr)                                                     \
    do                                                                        \
    {                                                                         \
        g_tests_run++;                                                        \
        if (!(expr))                                                          \
        {                                                                     \
            g_tests_failed++;                                                 \
            (void)fprintf(stderr, "FAIL [%s:%d]: %s\n",                       \
                          __FILE__, __LINE__, #expr);                         \
        }                                                                     \
    } while (0)

#define ASSERT_EQ_INT(expected, actual)                                       \
    do                                                                        \
    {                                                                         \
        int exp_val = (int)(expected);                                        \
        int act_val = (int)(actual);                                          \
        g_tests_run++;                                                        \
        if (exp_val != act_val)                                               \
        {                                                                     \
            g_tests_failed++;                                                 \
            (void)fprintf(stderr, "FAIL [%s:%d]: expected %d, got %d (%s)\n", \
                          __FILE__, __LINE__, exp_val, act_val, #actual);     \
        }                                                                     \
    } while (0)

static void test_adc_bounds_and_scaling(void)
{
    ASSERT_TRUE(!FireDetector_IsAdcValid(0U));
    ASSERT_TRUE(!FireDetector_IsAdcValid(49U));
    ASSERT_TRUE(FireDetector_IsAdcValid(50U));
    ASSERT_TRUE(FireDetector_IsAdcValid(2048U));
    ASSERT_TRUE(FireDetector_IsAdcValid(4050U));
    ASSERT_TRUE(!FireDetector_IsAdcValid(4051U));
    ASSERT_TRUE(!FireDetector_IsAdcValid(4095U));

    /* Exact threshold boundaries: 1638 -> 40.0% smoke; 2253 -> 55.02C temp */
    ASSERT_TRUE(FireDetector_AdcToSmokePct(0U) == 0.0f);
    ASSERT_TRUE(FireDetector_AdcToSmokePct(4095U) == 100.0f);
    ASSERT_TRUE(FireDetector_AdcToSmokePct(1637U) < FIRE_DETECTOR_SMOKE_THRESHOLD_PCT);
    ASSERT_TRUE(FireDetector_AdcToSmokePct(1638U) >= FIRE_DETECTOR_SMOKE_THRESHOLD_PCT);

    ASSERT_TRUE(FireDetector_AdcToTempC(2252U) < FIRE_DETECTOR_TEMP_THRESHOLD_C);
    ASSERT_TRUE(FireDetector_AdcToTempC(2253U) >= FIRE_DETECTOR_TEMP_THRESHOLD_C);
}

static void test_smoke_debounce_and_reset(void)
{
    FireDetector_t det;
    FireDetector_Init(&det);

    ASSERT_EQ_INT(SYS_STATE_NORMAL, det.state);

    /* 2 consecutive smoke violations should NOT trigger alarm */
    ASSERT_EQ_INT(SYS_STATE_NORMAL, FireDetector_Update(&det, 1638U, 1000U, false));
    ASSERT_EQ_INT(1, det.smoke_violation_count);
    ASSERT_EQ_INT(SYS_STATE_NORMAL, FireDetector_Update(&det, 1700U, 1000U, false));
    ASSERT_EQ_INT(2, det.smoke_violation_count);

    /* Single normal sample must immediately reset counter to 0 */
    ASSERT_EQ_INT(SYS_STATE_NORMAL, FireDetector_Update(&det, 1637U, 1000U, false));
    ASSERT_EQ_INT(0, det.smoke_violation_count);

    /* 3 consecutive violations trigger SYS_STATE_ALARM */
    ASSERT_EQ_INT(SYS_STATE_NORMAL, FireDetector_Update(&det, 1638U, 1000U, false));
    ASSERT_EQ_INT(SYS_STATE_NORMAL, FireDetector_Update(&det, 1638U, 1000U, false));
    ASSERT_EQ_INT(SYS_STATE_ALARM,  FireDetector_Update(&det, 1638U, 1000U, false));
    ASSERT_EQ_INT(3, det.smoke_violation_count);

    /* Pressing reset while smoke is still >= 40% must keep ALARM latched */
    ASSERT_EQ_INT(SYS_STATE_ALARM, FireDetector_Update(&det, 1638U, 1000U, true));

    /* Smoke drops below threshold without reset -> ALARM remains latched */
    ASSERT_EQ_INT(SYS_STATE_ALARM, FireDetector_Update(&det, 500U, 1000U, false));
    ASSERT_EQ_INT(0, det.smoke_violation_count);

    /* Pressing reset when both smoke and temp are safe clears ALARM -> NORMAL */
    ASSERT_EQ_INT(SYS_STATE_NORMAL, FireDetector_Update(&det, 500U, 1000U, true));
}

static void test_independent_counters_and_temp_alarm(void)
{
    FireDetector_t det;
    FireDetector_Init(&det);

    /* Alternating 2 smoke then 2 temp must never combine into 3 */
    ASSERT_EQ_INT(SYS_STATE_NORMAL, FireDetector_Update(&det, 1800U, 1000U, false));
    ASSERT_EQ_INT(SYS_STATE_NORMAL, FireDetector_Update(&det, 1800U, 1000U, false));
    ASSERT_EQ_INT(SYS_STATE_NORMAL, FireDetector_Update(&det, 500U,  2253U, false));
    ASSERT_EQ_INT(0, det.smoke_violation_count);
    ASSERT_EQ_INT(1, det.temp_violation_count);
    ASSERT_EQ_INT(SYS_STATE_NORMAL, FireDetector_Update(&det, 500U,  2253U, false));
    ASSERT_EQ_INT(2, det.temp_violation_count);

    /* 3rd consecutive temp tick enters ALARM */
    ASSERT_EQ_INT(SYS_STATE_ALARM,  FireDetector_Update(&det, 500U,  2253U, false));

    /* Reset rejected while temp >= 55C */
    ASSERT_EQ_INT(SYS_STATE_ALARM,  FireDetector_Update(&det, 500U,  2253U, true));

    /* Reset accepted once temp < 55C */
    ASSERT_EQ_INT(SYS_STATE_NORMAL, FireDetector_Update(&det, 500U,  2252U, true));
}

static void test_fault_priority_and_recovery(void)
{
    FireDetector_t det;
    FireDetector_Init(&det);

    /* Build 2 consecutive violations, then inject low fault -> immediate FAULT & counter clear */
    ASSERT_EQ_INT(SYS_STATE_NORMAL, FireDetector_Update(&det, 1800U, 2400U, false));
    ASSERT_EQ_INT(SYS_STATE_NORMAL, FireDetector_Update(&det, 1800U, 2400U, false));
    ASSERT_EQ_INT(SYS_STATE_FAULT,  FireDetector_Update(&det, 49U,   2400U, false));
    ASSERT_TRUE(det.smoke_fault);
    ASSERT_TRUE(!det.temp_fault);
    ASSERT_EQ_INT(0, det.smoke_violation_count);
    ASSERT_EQ_INT(0, det.temp_violation_count);

    /* High fault on temperature */
    ASSERT_EQ_INT(SYS_STATE_FAULT,  FireDetector_Update(&det, 500U,  4051U, false));
    ASSERT_TRUE(!det.smoke_fault);
    ASSERT_TRUE(det.temp_fault);

    /* Auto-recover to NORMAL when valid again */
    ASSERT_EQ_INT(SYS_STATE_NORMAL, FireDetector_Update(&det, 500U,  1000U, false));
    ASSERT_TRUE(!det.smoke_fault);
    ASSERT_TRUE(!det.temp_fault);

    /* Fault overrides active ALARM immediately */
    ASSERT_EQ_INT(SYS_STATE_NORMAL, FireDetector_Update(&det, 1800U, 1000U, false));
    ASSERT_EQ_INT(SYS_STATE_NORMAL, FireDetector_Update(&det, 1800U, 1000U, false));
    ASSERT_EQ_INT(SYS_STATE_ALARM,  FireDetector_Update(&det, 1800U, 1000U, false));
    ASSERT_EQ_INT(SYS_STATE_FAULT,  FireDetector_Update(&det, 0U,    1000U, false));
}

static void test_null_guards(void)
{
    SensorSimSample_t sample;

    FireDetector_Init(NULL);
    ASSERT_EQ_INT(SYS_STATE_FAULT, FireDetector_Update(NULL, 500U, 1000U, false));
    SensorSim_Init(NULL);
    ASSERT_TRUE(!SensorSim_NextSample(NULL, &sample));
}

static void test_scripted_simulation_sequence(void)
{
    static const SystemState_t kExpectedStates[] = {
        SYS_STATE_NORMAL, /* 0: Normal baseline 1 */
        SYS_STATE_NORMAL, /* 1: Normal baseline 2 */
        SYS_STATE_NORMAL, /* 2: Normal baseline 3 */
        SYS_STATE_NORMAL, /* 3: Transient smoke 1/3 */
        SYS_STATE_NORMAL, /* 4: Transient smoke 2/3 */
        SYS_STATE_NORMAL, /* 5: Spike cleared */
        SYS_STATE_NORMAL, /* 6: Smoke violation 1/3 */
        SYS_STATE_NORMAL, /* 7: Smoke violation 2/3 */
        SYS_STATE_ALARM,  /* 8: Smoke violation 3/3 -> ALARM */
        SYS_STATE_ALARM,  /* 9: Reset while active -> stays ALARM */
        SYS_STATE_ALARM,  /* 10: Smoke cleared, no reset -> stays ALARM */
        SYS_STATE_NORMAL, /* 11: Reset while clear -> NORMAL */
        SYS_STATE_NORMAL, /* 12: Temp violation 1/3 */
        SYS_STATE_NORMAL, /* 13: Temp violation 2/3 */
        SYS_STATE_ALARM,  /* 14: Temp violation 3/3 -> ALARM */
        SYS_STATE_FAULT,  /* 15: Smoke open (<50) -> FAULT */
        SYS_STATE_FAULT,  /* 16: Temp short (>4050) -> FAULT */
        SYS_STATE_NORMAL, /* 17: Sensors restored -> NORMAL */
        SYS_STATE_NORMAL  /* 18: Normal steady state */
    };

    FireDetector_t    det;
    SensorSim_t       sim;
    SensorSimSample_t sample;
    size_t            seq_len = SensorSim_GetLength();
    size_t            i       = 0U;

    ASSERT_EQ_INT((int)(sizeof(kExpectedStates) / sizeof(kExpectedStates[0])), (int)seq_len);

    FireDetector_Init(&det);
    SensorSim_Init(&sim);

    (void)printf("\n--- Scripted 1 Hz Simulation Telemetry ---\n");
    for (i = 0U; i < seq_len; i++)
    {
        SystemState_t st;
        uint32_t smoke_x10 = 0U;
        uint32_t temp_x10  = 0U;

        ASSERT_TRUE(SensorSim_NextSample(&sim, &sample));
        st = FireDetector_Update(&det, sample.raw_smoke_adc, sample.raw_temp_adc, sample.reset_pressed);

        smoke_x10 = (uint32_t)(det.smoke_pct * 10.0f + 0.5f);
        temp_x10  = (uint32_t)(det.temp_c * 10.0f + 0.5f);

        (void)printf("[T=%04lus] SMOKE=%2lu.%1lu%% (raw=%4u) | TEMP=%2lu.%1luC (raw=%4u) | STATE=%-6s | RST=%u | %s\n",
                     (unsigned long)i,
                     (unsigned long)(smoke_x10 / 10U),
                     (unsigned long)(smoke_x10 % 10U),
                     (unsigned int)det.raw_smoke_adc,
                     (unsigned long)(temp_x10 / 10U),
                     (unsigned long)(temp_x10 % 10U),
                     (unsigned int)det.raw_temp_adc,
                     FireDetector_StateToString(st),
                     sample.reset_pressed ? 1U : 0U,
                     sample.label);

        ASSERT_EQ_INT(kExpectedStates[i], st);
    }

    /* Verify wrap-around back to index 0 */
    ASSERT_TRUE(SensorSim_NextSample(&sim, &sample));
    ASSERT_EQ_INT(500U, sample.raw_smoke_adc);
}

int main(void)
{
    printf("sizeof(FireDetector_t)=%zu B, sizeof(SensorSim_t)=%zu B\n",
       sizeof(FireDetector_t), sizeof(SensorSim_t));
    
    test_adc_bounds_and_scaling();
    test_smoke_debounce_and_reset();
    test_independent_counters_and_temp_alarm();
    test_fault_priority_and_recovery();
    test_null_guards();
    test_scripted_simulation_sequence();

    (void)printf("\nTests run: %d, Failures: %d\n", g_tests_run, g_tests_failed);

    return (g_tests_failed == 0) ? EXIT_SUCCESS : EXIT_FAILURE;
}
