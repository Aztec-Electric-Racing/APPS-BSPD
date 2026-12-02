//
// Integration tests: one whole pass of the main loop, many passes in a row.
//
// Unit tests check one function at a time. These feed raw "ADC" readings and a
// clock into AppsProcess() (the same function main.c calls) and check what the
// board would do: DAC values, inhibit signal, faults and latch.
//

#include "unity.h"
#include "apps_pipeline.h"

/*
 * Default calibration from LoadDefaultCalibration() in main.c
 * (sensor-side counts). Both sensors travel 835 counts.
 */
#define S1_LOWER 1914U
#define S1_UPPER 2749U
#define S2_LOWER 1079U
#define S2_UPPER 1914U

/*
 * Raw ADC readings for pedal positions, as the board would see them.
 * Each is raw ADC counts; AdcToSensorCounts() turns them into sensor counts.
 * Worked out by hand, e.g. 50%: raw 1678 -> (1678*100+36)/72 = 2331 on
 * sensor 1 and raw 1077 -> 1496 on sensor 2; both are 417 counts above
 * their lower limit, 417*1000/835 = 499 permille.
 *
 *                      S1 raw  S2 raw    throttle permille
 */
#define S1_RAW_0     1378U  /* released: sensor counts 1914 / 1079      0 */
#define S2_RAW_0      777U
#define S1_RAW_10    1438U  /*                                         100 */
#define S2_RAW_10     837U
#define S1_RAW_25    1528U  /*                                         250 */
#define S2_RAW_25     927U
#define S1_RAW_50    1678U  /*                                         499 */
#define S2_RAW_50    1077U
#define S1_RAW_75    1829U  /*                                         750 */
#define S2_RAW_75    1228U
#define S1_RAW_100   1979U  /* fully pressed: 2749 / 1914             1000 */
#define S2_RAW_100   1378U

/* Pedal just inside / just outside the 5.0% "unlatch" limit. */
#define S1_RAW_AT_CLEAR     1408U  /* sensor counts 1956 / 1121 -> 50 permille */
#define S2_RAW_AT_CLEAR      807U
#define S1_RAW_ABOVE_CLEAR  1408U  /* sensor 2 reads one count higher -> 51   */
#define S2_RAW_ABOVE_CLEAR   808U

/* Brake reference: 0.49 V released, 1.24 V engaged, in 12-bit counts. */
#define BRAKE_RELEASED_ADC   608U
#define BRAKE_PRESSED_ADC   1538U

/* What the DAC outputs should be with the default calibration:
 * offset = 1914 - 1079 = 835, tolerance = 10% of 835 = 83. */
#define DAC1_EXPECTED  918U
#define DAC2_EXPECTED  752U

static AppsCalibration_t cal;
static AppsState_t       state;
static AppsOutputs_t     out;

/* Run one loop pass. */
static void Step(uint16_t s1Raw, uint16_t s2Raw, uint16_t brakeRaw, uint32_t nowMs)
{
    AppsInputs_t in;
    in.apps1Adc = s1Raw;
    in.apps2Adc = s2Raw;
    in.brakeAdc = brakeRaw;
    in.nowMs    = nowMs;
    AppsProcess(&cal, &state, &in, &out);
}

void setUp(void)
{
    cal.sens1Lower = S1_LOWER;
    cal.sens1Upper = S1_UPPER;
    cal.sens2Lower = S2_LOWER;
    cal.sens2Upper = S2_UPPER;
    AppsStateInit(&state);
    out.sensorsValid = 0U;
}

void tearDown(void) {}

/* Common starting point for most scenarios: powered up, pedal released, so the
 * power-up latch has cleared and the output is enabled. */
static void PowerUpWithPedalReleased(uint32_t nowMs)
{
    Step(S1_RAW_0, S2_RAW_0, BRAKE_RELEASED_ADC, nowMs);
    TEST_ASSERT_EQUAL_UINT8(1, out.inhibitHigh);
}

/*
 *********************************************
 * Power-up
 *********************************************
 */

void test_power_up_starts_latched_before_first_pass(void)
{
    TEST_ASSERT_EQUAL_UINT8(1, state.throttleBrakeLatched);
}

void test_power_up_with_pedal_released_enables_output(void)
{
    Step(S1_RAW_0, S2_RAW_0, BRAKE_RELEASED_ADC, 0U);

    TEST_ASSERT_EQUAL_UINT8(1, out.sensorsValid);
    TEST_ASSERT_EQUAL_UINT16(0, out.throttlePermille);
    TEST_ASSERT_EQUAL_UINT8(0, out.appsFault);
    TEST_ASSERT_EQUAL_UINT8(0, out.throttleBrakeLatched);
    TEST_ASSERT_EQUAL_UINT8(1, out.inhibitHigh);
    TEST_ASSERT_EQUAL_UINT32(DAC1_EXPECTED, out.dac1Out);
    TEST_ASSERT_EQUAL_UINT32(DAC2_EXPECTED, out.dac2Out);
}

void test_power_up_with_pedal_already_pressed_stays_inhibited(void)
{
    Step(S1_RAW_50, S2_RAW_50, BRAKE_RELEASED_ADC, 0U);

    TEST_ASSERT_EQUAL_UINT8(1, out.sensorsValid);
    TEST_ASSERT_EQUAL_UINT8(0, out.appsFault);
    TEST_ASSERT_EQUAL_UINT8(1, out.throttleBrakeLatched);
    TEST_ASSERT_EQUAL_UINT8(0, out.inhibitHigh);
}

/*
 *********************************************
 * Pedal sweep: raw ADC all the way to the permille output
 *********************************************
 */

void test_sweep_pedal_0_percent(void)
{
    Step(S1_RAW_0, S2_RAW_0, BRAKE_RELEASED_ADC, 0U);
    TEST_ASSERT_EQUAL_UINT16(0, out.apps1Permille);
    TEST_ASSERT_EQUAL_UINT16(0, out.apps2Permille);
    TEST_ASSERT_EQUAL_UINT16(0, out.throttlePermille);
}

void test_sweep_pedal_10_percent(void)
{
    PowerUpWithPedalReleased(0U);
    Step(S1_RAW_10, S2_RAW_10, BRAKE_RELEASED_ADC, 10U);
    TEST_ASSERT_EQUAL_UINT16(99, out.apps1Permille);
    TEST_ASSERT_EQUAL_UINT16(100, out.apps2Permille);
    TEST_ASSERT_EQUAL_UINT16(100, out.throttlePermille);
    TEST_ASSERT_EQUAL_UINT8(1, out.inhibitHigh);
}

void test_sweep_pedal_25_percent(void)
{
    PowerUpWithPedalReleased(0U);
    Step(S1_RAW_25, S2_RAW_25, BRAKE_RELEASED_ADC, 10U);
    TEST_ASSERT_EQUAL_UINT16(249, out.apps1Permille);
    TEST_ASSERT_EQUAL_UINT16(250, out.apps2Permille);
    TEST_ASSERT_EQUAL_UINT16(250, out.throttlePermille);
    TEST_ASSERT_EQUAL_UINT8(1, out.inhibitHigh);
}

void test_sweep_pedal_50_percent(void)
{
    PowerUpWithPedalReleased(0U);
    Step(S1_RAW_50, S2_RAW_50, BRAKE_RELEASED_ADC, 10U);
    TEST_ASSERT_EQUAL_UINT16(499, out.apps1Permille);
    TEST_ASSERT_EQUAL_UINT16(499, out.apps2Permille);
    TEST_ASSERT_EQUAL_UINT16(499, out.throttlePermille);
    TEST_ASSERT_EQUAL_UINT8(1, out.inhibitHigh);
}

void test_sweep_pedal_75_percent(void)
{
    PowerUpWithPedalReleased(0U);
    Step(S1_RAW_75, S2_RAW_75, BRAKE_RELEASED_ADC, 10U);
    TEST_ASSERT_EQUAL_UINT16(749, out.apps1Permille);
    TEST_ASSERT_EQUAL_UINT16(750, out.apps2Permille);
    TEST_ASSERT_EQUAL_UINT16(750, out.throttlePermille);
    TEST_ASSERT_EQUAL_UINT8(1, out.inhibitHigh);
}

void test_sweep_pedal_100_percent(void)
{
    PowerUpWithPedalReleased(0U);
    Step(S1_RAW_100, S2_RAW_100, BRAKE_RELEASED_ADC, 10U);
    TEST_ASSERT_EQUAL_UINT16(1000, out.apps1Permille);
    TEST_ASSERT_EQUAL_UINT16(1000, out.apps2Permille);
    TEST_ASSERT_EQUAL_UINT16(1000, out.throttlePermille);
    TEST_ASSERT_EQUAL_UINT8(0, out.appsFault);
    TEST_ASSERT_EQUAL_UINT8(1, out.inhibitHigh);
}

void test_dac_outputs_do_not_change_across_the_sweep(void)
{
    PowerUpWithPedalReleased(0U);
    Step(S1_RAW_75, S2_RAW_75, BRAKE_RELEASED_ADC, 10U);
    TEST_ASSERT_EQUAL_UINT32(DAC1_EXPECTED, out.dac1Out);
    TEST_ASSERT_EQUAL_UINT32(DAC2_EXPECTED, out.dac2Out);
}

/*
 *********************************************
 * Unplugged / shorted sensors
 *********************************************
 */

void test_sensor1_unplugged_shuts_everything_down(void)
{
    PowerUpWithPedalReleased(0U);
    Step(0U, S2_RAW_0, BRAKE_RELEASED_ADC, 10U);

    TEST_ASSERT_EQUAL_UINT8(0, out.sensorsValid);
    TEST_ASSERT_EQUAL_UINT16(0, out.throttlePermille);
    TEST_ASSERT_EQUAL_UINT8(1, out.appsFault);
    TEST_ASSERT_EQUAL_UINT32(0, out.dac1Out);
    TEST_ASSERT_EQUAL_UINT32(0, out.dac2Out);
    TEST_ASSERT_EQUAL_UINT8(1, out.throttleBrakeLatched);
    TEST_ASSERT_EQUAL_UINT8(0, out.inhibitHigh);
}

void test_sensor2_unplugged_shuts_everything_down(void)
{
    PowerUpWithPedalReleased(0U);
    Step(S1_RAW_0, 0U, BRAKE_RELEASED_ADC, 10U);

    TEST_ASSERT_EQUAL_UINT8(0, out.sensorsValid);
    TEST_ASSERT_EQUAL_UINT8(1, out.appsFault);
    TEST_ASSERT_EQUAL_UINT32(0, out.dac1Out);
    TEST_ASSERT_EQUAL_UINT32(0, out.dac2Out);
    TEST_ASSERT_EQUAL_UINT8(0, out.inhibitHigh);
}

void test_sensor1_shorted_high_shuts_everything_down(void)
{
    PowerUpWithPedalReleased(0U);
    Step(4095U, S2_RAW_0, BRAKE_RELEASED_ADC, 10U);

    TEST_ASSERT_EQUAL_UINT8(0, out.sensorsValid);
    TEST_ASSERT_EQUAL_UINT8(1, out.appsFault);
    TEST_ASSERT_EQUAL_UINT8(0, out.inhibitHigh);
}

void test_reconnecting_sensor_restores_output_when_pedal_is_released(void)
{
    PowerUpWithPedalReleased(0U);
    Step(0U, S2_RAW_0, BRAKE_RELEASED_ADC, 10U);
    TEST_ASSERT_EQUAL_UINT8(0, out.inhibitHigh);

    Step(S1_RAW_0, S2_RAW_0, BRAKE_RELEASED_ADC, 20U);
    TEST_ASSERT_EQUAL_UINT8(1, out.sensorsValid);
    TEST_ASSERT_EQUAL_UINT8(0, out.appsFault);
    TEST_ASSERT_EQUAL_UINT8(1, out.inhibitHigh);
}

void test_reconnecting_sensor_with_pedal_pressed_stays_inhibited(void)
{
    PowerUpWithPedalReleased(0U);
    Step(0U, S2_RAW_0, BRAKE_RELEASED_ADC, 10U);

    Step(S1_RAW_50, S2_RAW_50, BRAKE_RELEASED_ADC, 20U);
    TEST_ASSERT_EQUAL_UINT8(1, out.sensorsValid);
    TEST_ASSERT_EQUAL_UINT8(1, out.throttleBrakeLatched);
    TEST_ASSERT_EQUAL_UINT8(0, out.inhibitHigh);
}

/*
 *********************************************
 * Sensors disagree (100 ms mismatch timer)
 *********************************************
 */

void test_mismatch_just_at_100ms_is_not_a_fault_yet(void)
{
    PowerUpWithPedalReleased(900U);
    Step(S1_RAW_50, S2_RAW_0, BRAKE_RELEASED_ADC, 1000U);   /* timer starts */
    TEST_ASSERT_EQUAL_UINT8(0, out.appsFault);
    Step(S1_RAW_50, S2_RAW_0, BRAKE_RELEASED_ADC, 1100U);   /* exactly 100 ms */
    TEST_ASSERT_EQUAL_UINT8(0, out.appsFault);
}

void test_mismatch_longer_than_100ms_inhibits_output(void)
{
    PowerUpWithPedalReleased(900U);
    Step(S1_RAW_50, S2_RAW_0, BRAKE_RELEASED_ADC, 1000U);
    Step(S1_RAW_50, S2_RAW_0, BRAKE_RELEASED_ADC, 1101U);   /* 101 ms */

    TEST_ASSERT_EQUAL_UINT8(1, out.sensorsValid);
    TEST_ASSERT_EQUAL_UINT8(1, out.appsFault);
    TEST_ASSERT_EQUAL_UINT8(1, out.throttleBrakeLatched);
    TEST_ASSERT_EQUAL_UINT8(0, out.inhibitHigh);
}

void test_output_recovers_once_sensors_agree_and_pedal_is_released(void)
{
    PowerUpWithPedalReleased(900U);
    Step(S1_RAW_50, S2_RAW_0, BRAKE_RELEASED_ADC, 1000U);
    Step(S1_RAW_50, S2_RAW_0, BRAKE_RELEASED_ADC, 1101U);
    TEST_ASSERT_EQUAL_UINT8(0, out.inhibitHigh);

    Step(S1_RAW_0, S2_RAW_0, BRAKE_RELEASED_ADC, 1200U);
    TEST_ASSERT_EQUAL_UINT8(0, out.appsFault);
    TEST_ASSERT_EQUAL_UINT8(0, out.throttleBrakeLatched);
    TEST_ASSERT_EQUAL_UINT8(1, out.inhibitHigh);
}

void test_short_disagreement_glitch_is_ignored_and_timer_restarts(void)
{
    PowerUpWithPedalReleased(900U);
    Step(S1_RAW_50, S2_RAW_0, BRAKE_RELEASED_ADC, 1000U);   /* glitch begins */
    Step(S1_RAW_50, S2_RAW_0, BRAKE_RELEASED_ADC, 1050U);
    Step(S1_RAW_0,  S2_RAW_0, BRAKE_RELEASED_ADC, 1060U);   /* sensors agree again */
    TEST_ASSERT_EQUAL_UINT8(0, out.appsFault);

    Step(S1_RAW_50, S2_RAW_0, BRAKE_RELEASED_ADC, 1100U);   /* a NEW glitch begins */
    Step(S1_RAW_50, S2_RAW_0, BRAKE_RELEASED_ADC, 1180U);   /* only 80 ms into it */
    TEST_ASSERT_EQUAL_UINT8(0, out.appsFault);
}

void test_sensor_dropout_cancels_a_mismatch_in_progress(void)
{
    PowerUpWithPedalReleased(900U);
    Step(S1_RAW_50, S2_RAW_0, BRAKE_RELEASED_ADC, 1000U);   /* mismatch timer starts */
    Step(0U,        S2_RAW_0, BRAKE_RELEASED_ADC, 1050U);   /* sensor 1 drops out */
    TEST_ASSERT_EQUAL_UINT8(0, out.sensorsValid);

    Step(S1_RAW_50, S2_RAW_0, BRAKE_RELEASED_ADC, 1090U);   /* back, still disagreeing */
    Step(S1_RAW_50, S2_RAW_0, BRAKE_RELEASED_ADC, 1101U);   /* 101 ms after the FIRST
                                                               mismatch, but only 11 ms
                                                               since the dropout */
    TEST_ASSERT_EQUAL_UINT8(1, out.sensorsValid);
    TEST_ASSERT_EQUAL_UINT8(0, out.appsFault);
}

void test_mismatch_timing_survives_the_clock_wrapping_around(void)
{
    PowerUpWithPedalReleased(0xFFFFFF00U);
    Step(S1_RAW_50, S2_RAW_0, BRAKE_RELEASED_ADC, 0xFFFFFFF0U);  /* timer starts */
    Step(S1_RAW_50, S2_RAW_0, BRAKE_RELEASED_ADC, 0x00000054U);  /* 16 + 84 = 100 ms */
    TEST_ASSERT_EQUAL_UINT8(0, out.appsFault);
    Step(S1_RAW_50, S2_RAW_0, BRAKE_RELEASED_ADC, 0x00000055U);  /* 101 ms */
    TEST_ASSERT_EQUAL_UINT8(1, out.appsFault);
    TEST_ASSERT_EQUAL_UINT8(0, out.inhibitHigh);
}

/*
 *********************************************
 * Brake plus throttle
 *********************************************
 */

void test_brake_and_throttle_together_inhibits_output(void)
{
    PowerUpWithPedalReleased(0U);
    Step(S1_RAW_50, S2_RAW_50, BRAKE_PRESSED_ADC, 10U);

    TEST_ASSERT_EQUAL_UINT8(1, out.brakesPressed);
    TEST_ASSERT_EQUAL_UINT8(0, out.appsFault);
    TEST_ASSERT_EQUAL_UINT8(1, out.throttleBrakeLatched);
    TEST_ASSERT_EQUAL_UINT8(0, out.inhibitHigh);
}

void test_releasing_brake_alone_does_not_unlatch(void)
{
    PowerUpWithPedalReleased(0U);
    Step(S1_RAW_50, S2_RAW_50, BRAKE_PRESSED_ADC, 10U);
    Step(S1_RAW_50, S2_RAW_50, BRAKE_RELEASED_ADC, 20U);

    TEST_ASSERT_EQUAL_UINT8(0, out.brakesPressed);
    TEST_ASSERT_EQUAL_UINT8(1, out.throttleBrakeLatched);
    TEST_ASSERT_EQUAL_UINT8(0, out.inhibitHigh);
}

void test_lifting_pedal_after_brake_event_unlatches(void)
{
    PowerUpWithPedalReleased(0U);
    Step(S1_RAW_50, S2_RAW_50, BRAKE_PRESSED_ADC, 10U);
    Step(S1_RAW_50, S2_RAW_50, BRAKE_RELEASED_ADC, 20U);
    Step(S1_RAW_0,  S2_RAW_0,  BRAKE_RELEASED_ADC, 30U);

    TEST_ASSERT_EQUAL_UINT8(0, out.throttleBrakeLatched);
    TEST_ASSERT_EQUAL_UINT8(1, out.inhibitHigh);
}

void test_brake_with_light_throttle_does_not_inhibit(void)
{
    PowerUpWithPedalReleased(0U);
    Step(S1_RAW_10, S2_RAW_10, BRAKE_PRESSED_ADC, 10U);     /* 10% throttle */

    TEST_ASSERT_EQUAL_UINT8(1, out.brakesPressed);
    TEST_ASSERT_EQUAL_UINT8(0, out.throttleBrakeLatched);
    TEST_ASSERT_EQUAL_UINT8(1, out.inhibitHigh);
}

void test_brake_with_throttle_exactly_at_25_percent_inhibits(void)
{
    PowerUpWithPedalReleased(0U);
    Step(S1_RAW_25, S2_RAW_25, BRAKE_PRESSED_ADC, 10U);     /* 250 permille */

    TEST_ASSERT_EQUAL_UINT16(250, out.throttlePermille);
    TEST_ASSERT_EQUAL_UINT8(1, out.throttleBrakeLatched);
    TEST_ASSERT_EQUAL_UINT8(0, out.inhibitHigh);
}

void test_unlatch_needs_throttle_at_or_below_5_percent(void)
{
    PowerUpWithPedalReleased(0U);
    Step(S1_RAW_50, S2_RAW_50, BRAKE_PRESSED_ADC, 10U);     /* latch */

    Step(S1_RAW_ABOVE_CLEAR, S2_RAW_ABOVE_CLEAR, BRAKE_RELEASED_ADC, 20U);
    TEST_ASSERT_EQUAL_UINT16(51, out.throttlePermille);
    TEST_ASSERT_EQUAL_UINT8(1, out.throttleBrakeLatched);   /* 5.1%: still latched */

    Step(S1_RAW_AT_CLEAR, S2_RAW_AT_CLEAR, BRAKE_RELEASED_ADC, 30U);
    TEST_ASSERT_EQUAL_UINT16(50, out.throttlePermille);
    TEST_ASSERT_EQUAL_UINT8(0, out.throttleBrakeLatched);   /* 5.0%: unlatched */
    TEST_ASSERT_EQUAL_UINT8(1, out.inhibitHigh);
}

void test_brake_reading_is_reported_as_permille(void)
{
    Step(S1_RAW_0, S2_RAW_0, 0U, 0U);
    TEST_ASSERT_EQUAL_UINT16(0, out.brakePermille);
    Step(S1_RAW_0, S2_RAW_0, 4095U, 10U);
    TEST_ASSERT_EQUAL_UINT16(1000, out.brakePermille);
    TEST_ASSERT_EQUAL_UINT8(1, out.brakesPressed);
}

/*
 *********************************************
 * Bad calibration
 *********************************************
 */

void test_erased_flash_calibration_is_rejected_and_passes_nothing_through(void)
{
    cal.sens1Lower = 0xFFFFFFFFU;
    cal.sens1Upper = 0xFFFFFFFFU;
    cal.sens2Lower = 0xFFFFFFFFU;
    cal.sens2Upper = 0xFFFFFFFFU;

    TEST_ASSERT_EQUAL_UINT8(0, CalibrationIsValid(cal.sens1Lower, cal.sens1Upper,
                                                  cal.sens2Lower, cal.sens2Upper));
    Step(S1_RAW_0, S2_RAW_0, BRAKE_RELEASED_ADC, 0U);
    TEST_ASSERT_EQUAL_UINT8(0, out.sensorsValid);
    TEST_ASSERT_EQUAL_UINT8(0, out.inhibitHigh);
    TEST_ASSERT_EQUAL_UINT32(0, out.dac1Out);
    TEST_ASSERT_EQUAL_UINT32(0, out.dac2Out);
}

void test_inverted_calibration_is_rejected_and_passes_nothing_through(void)
{
    cal.sens1Lower = S1_UPPER;
    cal.sens1Upper = S1_LOWER;
    cal.sens2Lower = S2_UPPER;
    cal.sens2Upper = S2_LOWER;

    TEST_ASSERT_EQUAL_UINT8(0, CalibrationIsValid(cal.sens1Lower, cal.sens1Upper,
                                                  cal.sens2Lower, cal.sens2Upper));
    Step(S1_RAW_0,   S2_RAW_0,   BRAKE_RELEASED_ADC, 0U);
    TEST_ASSERT_EQUAL_UINT8(0, out.inhibitHigh);
    Step(S1_RAW_50,  S2_RAW_50,  BRAKE_RELEASED_ADC, 10U);
    TEST_ASSERT_EQUAL_UINT8(0, out.inhibitHigh);
    Step(S1_RAW_100, S2_RAW_100, BRAKE_RELEASED_ADC, 20U);
    TEST_ASSERT_EQUAL_UINT8(0, out.inhibitHigh);
}

void test_default_calibration_is_accepted(void)
{
    TEST_ASSERT_EQUAL_UINT8(1, CalibrationIsValid(cal.sens1Lower, cal.sens1Upper,
                                                  cal.sens2Lower, cal.sens2Upper));
}

/*
 *********************************************
 * A calibration where the two sensors have different ranges
 * (the default calibration has equal ranges, which hides mix-ups).
 *
 *   Sensor 1: 1914 to 2749  (range 835)
 *   Sensor 2: 1079 to 1579  (range 500)
 *
 * At half pedal: sensor 1 = 1914 + 417 = 2331 (raw 1678),
 *                sensor 2 = 1079 + 250 = 1329 (raw 957).
 *   permille1 = 417*1000/835 = 499,  permille2 = 250*1000/500 = 500
 *********************************************
 */

#define S2_RAW_50_NARROW  957U

void test_each_sensor_is_scaled_by_its_own_range(void)
{
    cal.sens2Upper = 1579U;

    Step(S1_RAW_0, S2_RAW_0, BRAKE_RELEASED_ADC, 0U);
    Step(S1_RAW_50, S2_RAW_50_NARROW, BRAKE_RELEASED_ADC, 10U);

    TEST_ASSERT_EQUAL_UINT8(1, out.sensorsValid);
    TEST_ASSERT_EQUAL_UINT16(499, out.apps1Permille);
    TEST_ASSERT_EQUAL_UINT16(500, out.apps2Permille);
    TEST_ASSERT_EQUAL_UINT16(500, out.throttlePermille);
    TEST_ASSERT_EQUAL_UINT8(0, out.appsFault);
}

void test_dac_tolerance_comes_from_sensor1_range(void)
{
    cal.sens2Upper = 1579U;

    Step(S1_RAW_0, S2_RAW_0, BRAKE_RELEASED_ADC, 0U);

    /* offset 835, tolerance 10% of sensor 1's 835 = 83 (not 10% of 500). */
    TEST_ASSERT_EQUAL_UINT32(918, out.dac1Out);
    TEST_ASSERT_EQUAL_UINT32(752, out.dac2Out);
}

/*
 *********************************************
 * Safety properties over every reading
 *
 * Instead of one hand-picked scenario, sweep a large grid of raw readings
 * through the loop (time ticking forward 10 ms per pass) and check rules that
 * must ALWAYS hold, whatever the pedal and brake are doing.
 *********************************************
 */

void test_rules_hold_for_a_sweep_of_every_sensor_reading(void)
{
    uint32_t now = 0U;
    uint16_t brakeValues[3] = { 0U, BRAKE_PRESSED_ADC, 4095U };

    for (uint16_t b = 0U; b < 3U; b++)
    {
        for (uint32_t a1 = 0U; a1 <= 4095U; a1 += 7U)
        {
            for (uint32_t a2 = 0U; a2 <= 4095U; a2 += 11U)
            {
                now += 10U;
                Step((uint16_t)a1, (uint16_t)a2, brakeValues[b], now);

                /* DAC outputs always fit the 12-bit DAC. */
                TEST_ASSERT_TRUE_MESSAGE(out.dac1Out <= 4095U, "dac1 above 4095");
                TEST_ASSERT_TRUE_MESSAGE(out.dac2Out <= 4095U, "dac2 above 4095");

                /* Throttle permille never leaves 0..1000. */
                TEST_ASSERT_TRUE_MESSAGE(out.throttlePermille <= 1000U, "throttle above 1000");

                /* Invalid sensors: everything off, fault raised. */
                if (!out.sensorsValid)
                {
                    TEST_ASSERT_TRUE_MESSAGE(out.dac1Out == 0U && out.dac2Out == 0U,
                                             "invalid sensors but DAC not zero");
                    TEST_ASSERT_TRUE_MESSAGE(out.appsFault == 1U,
                                             "invalid sensors but no fault");
                    TEST_ASSERT_TRUE_MESSAGE(out.inhibitHigh == 0U,
                                             "invalid sensors but output enabled");
                    TEST_ASSERT_TRUE_MESSAGE(out.throttlePermille == 0U,
                                             "invalid sensors but throttle not zero");
                }

                /* The output is only ever enabled when everything is healthy. */
                if (out.inhibitHigh)
                {
                    TEST_ASSERT_TRUE_MESSAGE(out.sensorsValid == 1U, "enabled with invalid sensors");
                    TEST_ASSERT_TRUE_MESSAGE(out.appsFault == 0U, "enabled during a fault");
                    TEST_ASSERT_TRUE_MESSAGE(out.throttleBrakeLatched == 0U, "enabled while latched");
                    TEST_ASSERT_TRUE_MESSAGE(!(out.brakesPressed && out.throttlePermille >= APPS_TRIP_PERMILLE),
                                             "enabled with brake and throttle together");
                }
            }
        }
    }
}

int main(void)
{
    UNITY_BEGIN();

    RUN_TEST(test_power_up_starts_latched_before_first_pass);
    RUN_TEST(test_power_up_with_pedal_released_enables_output);
    RUN_TEST(test_power_up_with_pedal_already_pressed_stays_inhibited);

    RUN_TEST(test_sweep_pedal_0_percent);
    RUN_TEST(test_sweep_pedal_10_percent);
    RUN_TEST(test_sweep_pedal_25_percent);
    RUN_TEST(test_sweep_pedal_50_percent);
    RUN_TEST(test_sweep_pedal_75_percent);
    RUN_TEST(test_sweep_pedal_100_percent);
    RUN_TEST(test_dac_outputs_do_not_change_across_the_sweep);

    RUN_TEST(test_sensor1_unplugged_shuts_everything_down);
    RUN_TEST(test_sensor2_unplugged_shuts_everything_down);
    RUN_TEST(test_sensor1_shorted_high_shuts_everything_down);
    RUN_TEST(test_reconnecting_sensor_restores_output_when_pedal_is_released);
    RUN_TEST(test_reconnecting_sensor_with_pedal_pressed_stays_inhibited);

    RUN_TEST(test_mismatch_just_at_100ms_is_not_a_fault_yet);
    RUN_TEST(test_mismatch_longer_than_100ms_inhibits_output);
    RUN_TEST(test_output_recovers_once_sensors_agree_and_pedal_is_released);
    RUN_TEST(test_short_disagreement_glitch_is_ignored_and_timer_restarts);
    RUN_TEST(test_sensor_dropout_cancels_a_mismatch_in_progress);
    RUN_TEST(test_mismatch_timing_survives_the_clock_wrapping_around);

    RUN_TEST(test_brake_and_throttle_together_inhibits_output);
    RUN_TEST(test_releasing_brake_alone_does_not_unlatch);
    RUN_TEST(test_lifting_pedal_after_brake_event_unlatches);
    RUN_TEST(test_brake_with_light_throttle_does_not_inhibit);
    RUN_TEST(test_brake_with_throttle_exactly_at_25_percent_inhibits);
    RUN_TEST(test_unlatch_needs_throttle_at_or_below_5_percent);
    RUN_TEST(test_brake_reading_is_reported_as_permille);

    RUN_TEST(test_erased_flash_calibration_is_rejected_and_passes_nothing_through);
    RUN_TEST(test_inverted_calibration_is_rejected_and_passes_nothing_through);
    RUN_TEST(test_default_calibration_is_accepted);

    RUN_TEST(test_each_sensor_is_scaled_by_its_own_range);
    RUN_TEST(test_dac_tolerance_comes_from_sensor1_range);

    RUN_TEST(test_rules_hold_for_a_sweep_of_every_sensor_reading);

    return UNITY_END();
}
