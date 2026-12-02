//
// Created by kami on 12/2/2026.
//

#include "unity.h"
#include "apps_logic.h"

/*
 * BrakeIsPressed() takes raw brake ADC counts (0-4095).
 *
 * The threshold is the midpoint of the measured brake voltages
 * (0.49 V released, 1.24 V engaged):
 *
 *   (490 + 1240) / 2 = 865 mV
 *   (865 * 4095 + 1650) / 3300 = 1073 counts
 *
 * Defined here so the tests don't depend on firmware macros. If someone
 * changes the threshold in apps_logic.c by accident, these tests fail.
 */
#define BRAKE_THRESHOLD 1073U

#define PRESSED  1
#define RELEASED 0

void setUp(void) {}
void tearDown(void) {}

/*
 *********************************************
 * Released side
 *********************************************
 */

void test_brake_zero_is_released(void)
{
    TEST_ASSERT_EQUAL_UINT8(RELEASED, BrakeIsPressed(0U));
}

void test_brake_one_below_threshold_is_released(void)
{
    TEST_ASSERT_EQUAL_UINT8(RELEASED, BrakeIsPressed(BRAKE_THRESHOLD - 1U));
}

/*
 *********************************************
 * Pressed side
 *********************************************
 */

void test_brake_exactly_at_threshold_is_pressed(void)
{
    TEST_ASSERT_EQUAL_UINT8(PRESSED, BrakeIsPressed(BRAKE_THRESHOLD));
}

void test_brake_one_above_threshold_is_pressed(void)
{
    TEST_ASSERT_EQUAL_UINT8(PRESSED, BrakeIsPressed(BRAKE_THRESHOLD + 1U));
}

void test_brake_full_scale_is_pressed(void)
{
    TEST_ASSERT_EQUAL_UINT8(PRESSED, BrakeIsPressed(4095U));
}

int main(void)
{
    UNITY_BEGIN();

    RUN_TEST(test_brake_zero_is_released);
    RUN_TEST(test_brake_one_below_threshold_is_released);
    RUN_TEST(test_brake_exactly_at_threshold_is_pressed);
    RUN_TEST(test_brake_one_above_threshold_is_pressed);
    RUN_TEST(test_brake_full_scale_is_pressed);

    return UNITY_END();
}
