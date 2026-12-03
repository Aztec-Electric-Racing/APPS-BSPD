#include "apps_logic.h"

#include <stdio.h>
#include <stdlib.h>

static unsigned checks;
static unsigned failures;

#define CHECK(cond) do { \
  ++checks; \
  if (!(cond)) { \
    ++failures; \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
  } \
} while (0)

/* Default calibration endpoint voltages converted to sensor-side ADC counts,
 * matching LoadDefaultCalibration() in main.c. */
#define A1_LOW  ((uint16_t)((1.543 / 3.3) * 4095.0))
#define A1_HIGH ((uint16_t)((2.216 / 3.3) * 4095.0))
#define A2_LOW  ((uint16_t)((0.870 / 3.3) * 4095.0))
#define A2_HIGH ((uint16_t)((1.543 / 3.3) * 4095.0))

static uint16_t AdcForSensor(uint16_t sensor_counts)
{
  uint16_t best = 0U;
  uint32_t best_error = UINT32_MAX;
  for (uint32_t adc = 0U; adc <= APPS_LOGIC_ADC_MAX_COUNTS; ++adc)
  {
    uint16_t sensor = AppsLogic_AdcToSensorCounts((uint16_t)adc);
    if (((sensor_counts == A1_LOW) || (sensor_counts == A2_LOW)) &&
        (sensor < sensor_counts)) continue;
    if (((sensor_counts == A1_HIGH) || (sensor_counts == A2_HIGH)) &&
        (sensor > sensor_counts)) continue;
    uint32_t error = (sensor > sensor_counts) ? sensor - sensor_counts :
                                               sensor_counts - sensor;
    if (error < best_error)
    {
      best = (uint16_t)adc;
      best_error = error;
    }
  }
  return best;
}

static uint16_t AdcForAtLeastTravel(uint16_t lower, uint16_t upper,
                                    uint16_t target_permille)
{
  for (uint32_t adc = 0U; adc <= APPS_LOGIC_ADC_MAX_COUNTS; ++adc)
  {
    uint16_t sensor = AppsLogic_AdcToSensorCounts((uint16_t)adc);
    uint16_t travel = AppsLogic_Normalize(sensor, lower, upper);
    if ((sensor >= lower) && (sensor <= upper) &&
        (travel >= target_permille)) return (uint16_t)adc;
  }
  return APPS_LOGIC_ADC_MAX_COUNTS;
}

static uint16_t AdcForAtMostTravel(uint16_t lower, uint16_t upper,
                                   uint16_t target_permille)
{
  uint16_t best_adc = 0U;
  uint16_t best_travel = 0U;
  for (uint32_t adc = 0U; adc <= APPS_LOGIC_ADC_MAX_COUNTS; ++adc)
  {
    uint16_t sensor = AppsLogic_AdcToSensorCounts((uint16_t)adc);
    uint16_t travel = AppsLogic_Normalize(sensor, lower, upper);
    if ((sensor >= lower) && (sensor <= upper) &&
        (travel <= target_permille) && (travel >= best_travel))
    {
      best_adc = (uint16_t)adc;
      best_travel = travel;
    }
  }
  return best_adc;
}

static AppsLogicResult Step(AppsLogicState *state, uint16_t p1, uint16_t p2,
                            uint16_t brake, uint32_t tick)
{
  return AppsLogic_Update(state, p1, p2, brake,
                          A1_LOW, A1_HIGH, A2_LOW, A2_HIGH, tick);
}

int main(void)
{
  AppsLogicState state = {0U, 0U, 0U, 0U, 0U};
  AppsLogicResult r;
  uint16_t a1_0 = AdcForSensor(A1_LOW);
  uint16_t a2_0 = AdcForSensor(A2_LOW);
  uint16_t a1_5 = AdcForAtLeastTravel(A1_LOW, A1_HIGH, 50U);
  uint16_t a2_5 = AdcForAtLeastTravel(A2_LOW, A2_HIGH, 50U);
  uint16_t a1_2pct = AdcForAtMostTravel(A1_LOW, A1_HIGH, 20U);
  uint16_t a2_2pct = AdcForAtMostTravel(A2_LOW, A2_HIGH, 20U);
  uint16_t a1_2_5pct = AdcForSensor((uint16_t)(A1_LOW + (A1_HIGH-A1_LOW)*25U/1000U));
  uint16_t a2_2_5pct = AdcForSensor((uint16_t)(A2_LOW + (A2_HIGH-A2_LOW)*25U/1000U));
  uint16_t a2_4pct = AdcForSensor((uint16_t)(A2_LOW + (A2_HIGH-A2_LOW)*40U/1000U));
  uint16_t a1_3pct = AdcForAtLeastTravel(A1_LOW, A1_HIGH, 30U);
  uint16_t a2_3pct = AdcForAtLeastTravel(A2_LOW, A2_HIGH, 30U);
  uint16_t a1_25 = AdcForSensor((uint16_t)(A1_LOW + (A1_HIGH-A1_LOW)/4U));
  uint16_t a2_25 = AdcForSensor((uint16_t)(A2_LOW + (A2_HIGH-A2_LOW)/4U));
  uint16_t a1_40 = AdcForSensor((uint16_t)(A1_LOW + (A1_HIGH-A1_LOW)*40U/100U));
  uint16_t a2_40 = AdcForSensor((uint16_t)(A2_LOW + (A2_HIGH-A2_LOW)*40U/100U));
  uint16_t a2_45 = AdcForSensor((uint16_t)(A2_LOW + (A2_HIGH-A2_LOW)*45U/100U));
  uint16_t a2_49 = AdcForSensor((uint16_t)(A2_LOW + (A2_HIGH-A2_LOW)*49U/100U));
  uint16_t a2_55 = AdcForSensor((uint16_t)(A2_LOW + (A2_HIGH-A2_LOW)*55U/100U));
  uint16_t a1_100 = AdcForSensor(A1_HIGH);
  uint16_t a2_100 = AdcForSensor(A2_HIGH);
  uint16_t brake_released = APPS_LOGIC_BRAKE_ENGAGED_COUNTS - 1U;
  uint16_t brake_pressed = APPS_LOGIC_BRAKE_ENGAGED_COUNTS;

  CHECK(APPS_LOGIC_BRAKE_ENGAGED_COUNTS == 773U);
  CHECK(AppsLogic_AdcToSensorCounts(976U) == 1914U);

  /* Exact policy boundary independent of ADC quantization. */
  state.shutdown_latched = 1U;
  CHECK(AppsLogic_UpdateLatch(&state, 1U, 0U, 0U, 50U) == 1U);
  CHECK(AppsLogic_UpdateLatch(&state, 1U, 0U, 0U, 49U) == 0U);

  /* Valid released endpoints clear latch; both channels read zero travel. */
  r = Step(&state, a1_0, a2_0, brake_released, 0U);
  CHECK(r.sensors_valid && !r.apps_fault && !r.brake_pressed);
  CHECK(r.throttle_permille < APPS_LOGIC_CLEAR_PERMILLE && !r.shutdown_latched);
  CHECK(!r.inverter_enabled);

  /* Normal 25% demand with brake released is allowed. */
  r = Step(&state, a1_25, a2_25, brake_released, 10U);
  CHECK(r.sensors_valid && !r.apps_fault && r.throttle_permille >= 240U &&
        r.throttle_permille <= 260U && !r.shutdown_latched);
  CHECK(r.inverter_enabled);
  r = Step(&state, a1_100, a2_100, brake_released, 11U);
  CHECK(r.sensors_valid && !r.apps_fault && r.throttle_permille >= 990U &&
        !r.shutdown_latched && r.inverter_enabled);

  /* Brake threshold uses >=; exactly 25% does not trip, a larger demand does. */
  r = Step(&state, a1_25, a2_25, brake_pressed, 20U);
  CHECK(r.brake_pressed && r.throttle_permille <= APPS_LOGIC_TRIP_PERMILLE &&
        !r.shutdown_latched);
  r = Step(&state, a1_25 + 1U, a2_25 + 1U, brake_pressed, 21U);
  CHECK(r.throttle_permille > APPS_LOGIC_TRIP_PERMILLE && r.shutdown_latched);

  /* Once tripped, brake release alone cannot clear it; below 5% clears. */
  r = Step(&state, a1_25, a2_25, brake_released, 30U);
  CHECK(r.shutdown_latched);
  r = Step(&state, a1_5, a2_5, brake_released, 31U);
  CHECK(r.throttle_permille >= APPS_LOGIC_CLEAR_PERMILLE && r.shutdown_latched);
  r = Step(&state, a1_0, a2_0, brake_released, 31U);
  CHECK(!r.shutdown_latched);

  /* Invalid low and high readings on either APPS input fault immediately. */
  r = Step(&state, 0U, a2_40, brake_released, 40U);
  CHECK(!r.sensors_valid && r.apps_fault && r.shutdown_latched &&
        !r.inverter_enabled);
  r = Step(&state, APPS_LOGIC_ADC_MAX_COUNTS, a2_40,
           brake_released, 41U);
  CHECK(!r.sensors_valid && r.apps_fault && r.shutdown_latched &&
        !r.inverter_enabled);
  r = Step(&state, a1_40, 0U, brake_released, 42U);
  CHECK(!r.sensors_valid && r.apps_fault && r.shutdown_latched &&
        !r.inverter_enabled);
  r = Step(&state, a1_40, APPS_LOGIC_ADC_MAX_COUNTS,
           brake_released, 43U);
  CHECK(!r.sensors_valid && r.apps_fault && r.shutdown_latched &&
        !r.inverter_enabled);

  /* Equal normalized travel is healthy, independent of different sensor volts. */
  state.shutdown_latched = 0U;
  r = Step(&state, a1_40, a2_40, brake_released, 50U);
  CHECK(r.sensors_valid && !r.apps_fault && r.mismatch_permille <= 10U);
  r = Step(&state, a1_40, a2_45, brake_released, 51U);
  CHECK(!r.apps_fault && r.mismatch_permille <= APPS_LOGIC_MISMATCH_PERMILLE);
  r = Step(&state, a1_40, a2_49, brake_released, 52U);
  CHECK(!r.apps_fault && !r.mismatch_timing &&
        r.mismatch_permille <= APPS_LOGIC_MISMATCH_PERMILLE);

  /* 15-point mismatch is pending at exactly 100ms, faults after 100ms. */
  r = Step(&state, a1_40, a2_55, brake_released, 100U);
  CHECK(r.mismatch_timing && !r.apps_fault && !r.shutdown_latched &&
        !r.inverter_enabled);
  r = Step(&state, a1_40, a2_55, brake_released, 200U);
  CHECK(!r.apps_fault && !r.inverter_enabled);
  r = Step(&state, a1_40, a2_55, brake_released, 201U);
  CHECK(r.apps_fault && r.shutdown_latched && !r.inverter_enabled);

  /* A short mismatch that resolves does not trip; time wrap is handled unsigned. */
  state.shutdown_latched = 0U;
  r = Step(&state, a1_0, a2_0, brake_released, 300U);
  r = Step(&state, a1_40, a2_55, brake_released, 310U);
  CHECK(r.mismatch_timing && !r.inverter_enabled);
  r = Step(&state, a1_40, a2_40, brake_released, 350U);
  CHECK(!r.mismatch_timing && !r.apps_fault && !r.shutdown_latched &&
        r.inverter_enabled);
  r = Step(&state, a1_40, a2_55, brake_released, UINT32_MAX-50U);
  CHECK(!r.apps_fault);
  r = Step(&state, a1_40, a2_55, brake_released, 49U);
  CHECK(!r.apps_fault);
  r = Step(&state, a1_40, a2_55, brake_released, 50U);
  CHECK(r.apps_fault);

  /* No invalid brake low/high checks exist; brake is threshold-only. */
  state.shutdown_latched = 0U;
  r = Step(&state, a1_0, a2_0, 0U, 500U);
  CHECK(!r.brake_pressed && !r.apps_fault && !r.shutdown_latched);
  r = Step(&state, a1_0, a2_0, APPS_LOGIC_ADC_MAX_COUNTS, 501U);
  CHECK(r.brake_pressed && !r.apps_fault && !r.shutdown_latched);

  /* Sweep several counts across the threshold to model quantized/noisy ADC input. */
  for (uint16_t brake = 769U; brake <= 777U; ++brake)
  {
    r = Step(&state, a1_0, a2_0, brake, 502U + brake);
    CHECK(r.brake_pressed == (brake >= APPS_LOGIC_BRAKE_ENGAGED_COUNTS));
    CHECK(!r.apps_fault && !r.shutdown_latched);
  }

  /* A single threshold-crossing sample with demand above 25% trips and stays latched. */
  r = Step(&state, (uint16_t)(a1_25 + 1U), (uint16_t)(a2_25 + 1U),
           brake_pressed - 1U, 600U);
  CHECK(!r.brake_pressed && !r.shutdown_latched);
  CHECK(r.inverter_enabled);
  r = Step(&state, (uint16_t)(a1_25 + 1U), (uint16_t)(a2_25 + 1U),
           brake_pressed, 601U);
  CHECK(r.brake_pressed && r.shutdown_latched);
  CHECK(!r.inverter_enabled);
  r = Step(&state, (uint16_t)(a1_25 + 1U), (uint16_t)(a2_25 + 1U),
           brake_pressed - 1U, 602U);
  CHECK(!r.brake_pressed && r.shutdown_latched);
  CHECK(!r.inverter_enabled);

  /* 2/3% hysteresis: disable at <=2%, preserve state in the band, enable at >=3%. */
  AppsLogicState enable_state = {0U, 0U, 0U, 0U, 0U};
  r = Step(&enable_state, a1_2pct, a2_2pct, brake_released, 700U);
  CHECK(r.throttle_permille <= APPS_LOGIC_INVERTER_DISABLE_PERMILLE &&
        !r.inverter_enabled);
  r = Step(&enable_state, a1_2_5pct, a2_2_5pct, brake_released, 701U);
  CHECK((r.throttle_permille > APPS_LOGIC_INVERTER_DISABLE_PERMILLE) &&
        (r.throttle_permille < APPS_LOGIC_INVERTER_ENABLE_PERMILLE) &&
        !r.inverter_enabled);
  r = Step(&enable_state, a1_3pct, a2_3pct, brake_released, 702U);
  CHECK(r.throttle_permille >= APPS_LOGIC_INVERTER_ENABLE_PERMILLE &&
        r.apps1_permille >= APPS_LOGIC_INVERTER_ENABLE_PERMILLE &&
        r.apps2_permille >= APPS_LOGIC_INVERTER_ENABLE_PERMILLE &&
        r.inverter_enabled);
  r = Step(&enable_state, a1_2_5pct, a2_4pct, brake_released, 703U);
  CHECK(r.inverter_enabled);
  r = Step(&enable_state, a1_2pct, a2_4pct, brake_released, 704U);
  CHECK(!r.inverter_enabled);

  /* Both APPS channels must clear the low threshold before enabling. */
  enable_state.inverter_enabled = 0U;
  r = Step(&enable_state, a1_2pct, a2_4pct, brake_released, 705U);
  CHECK(r.apps1_permille <= APPS_LOGIC_INVERTER_DISABLE_PERMILLE &&
        r.apps2_permille > APPS_LOGIC_INVERTER_ENABLE_PERMILLE &&
        !r.inverter_enabled);

  printf("APPS logic tests: %u checks, %u failures\n", checks, failures);
  return failures ? EXIT_FAILURE : EXIT_SUCCESS;
}
