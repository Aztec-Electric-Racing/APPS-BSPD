#include "apps_logic.h"

static uint16_t NormalizeSensor(uint16_t sensor, uint16_t lower, uint16_t upper)
{
  if ((upper <= lower) || (sensor <= lower)) return 0U;
  uint32_t value = ((uint32_t)(sensor - lower) * 1000U) / (upper - lower);
  return (uint16_t)((value > 1000U) ? 1000U : value);
}

uint16_t AppsLogic_AdcToSensorCounts(uint16_t adc_counts)
{
  uint32_t sensor_counts = ((uint32_t)adc_counts * APPS_LOGIC_DIVIDER_DEN +
                            (APPS_LOGIC_DIVIDER_NUM / 2U)) /
                           APPS_LOGIC_DIVIDER_NUM;
  if (sensor_counts > APPS_LOGIC_ADC_MAX_COUNTS)
    sensor_counts = APPS_LOGIC_ADC_MAX_COUNTS;
  return (uint16_t)sensor_counts;
}

uint16_t AppsLogic_Normalize(uint16_t sensor_counts, uint16_t lower,
                             uint16_t upper)
{
  return NormalizeSensor(sensor_counts, lower, upper);
}

uint8_t AppsLogic_UpdateLatch(AppsLogicState *state, uint8_t sensors_valid,
                              uint8_t apps_fault, uint8_t brake_pressed,
                              uint16_t throttle_permille)
{
  if (!sensors_valid || apps_fault ||
      (brake_pressed && (throttle_permille > APPS_LOGIC_TRIP_PERMILLE)))
  {
    state->shutdown_latched = 1U;
  }
  else if (sensors_valid && !apps_fault &&
           (throttle_permille < APPS_LOGIC_CLEAR_PERMILLE))
  {
    state->shutdown_latched = 0U;
  }
  return state->shutdown_latched;
}

AppsLogicResult AppsLogic_Update(AppsLogicState *state,
                                 uint16_t apps1_adc,
                                 uint16_t apps2_adc,
                                 uint16_t brake_adc,
                                 uint16_t apps1_lower,
                                 uint16_t apps1_upper,
                                 uint16_t apps2_lower,
                                 uint16_t apps2_upper,
                                 uint32_t now_ms)
{
  AppsLogicResult result = {0};
  uint16_t sensor1 = AppsLogic_AdcToSensorCounts(apps1_adc);
  uint16_t sensor2 = AppsLogic_AdcToSensorCounts(apps2_adc);
  result.sensors_valid = (sensor1 >= apps1_lower) && (sensor1 <= apps1_upper) &&
                         (sensor2 >= apps2_lower) && (sensor2 <= apps2_upper);
  result.brake_pressed = brake_adc >= APPS_LOGIC_BRAKE_ENGAGED_COUNTS;
  result.brake_permille = (uint16_t)(((uint32_t)brake_adc * 1000U) /
                                     APPS_LOGIC_ADC_MAX_COUNTS);

  if (!result.sensors_valid)
  {
    state->mismatch_timing = 0U;
    state->apps_fault = 1U;
  }
  else
  {
    result.apps1_permille = NormalizeSensor(sensor1, apps1_lower, apps1_upper);
    result.apps2_permille = NormalizeSensor(sensor2, apps2_lower, apps2_upper);
    result.throttle_permille = (result.apps1_permille > result.apps2_permille) ?
                               result.apps1_permille : result.apps2_permille;
    result.mismatch_permille = (result.apps1_permille > result.apps2_permille) ?
        (result.apps1_permille - result.apps2_permille) :
        (result.apps2_permille - result.apps1_permille);

    if (result.mismatch_permille > APPS_LOGIC_MISMATCH_PERMILLE)
    {
      if (!state->mismatch_timing)
      {
        state->mismatch_timing = 1U;
        state->mismatch_start_ms = now_ms;
      }
      if ((uint32_t)(now_ms - state->mismatch_start_ms) >
          APPS_LOGIC_MISMATCH_TIME_MS)
        state->apps_fault = 1U;
    }
    else
    {
      state->mismatch_timing = 0U;
      state->apps_fault = 0U;
    }
  }

  result.apps_fault = state->apps_fault;

  (void)AppsLogic_UpdateLatch(state, result.sensors_valid, result.apps_fault,
                              result.brake_pressed, result.throttle_permille);

  /* Low pedal demand turns the PM100 enable off without setting a fault latch.
   * Hysteresis avoids toggling around the zero-demand threshold. */
  if (!result.sensors_valid || result.apps_fault || state->shutdown_latched ||
      state->mismatch_timing)
  {
    state->inverter_enabled = 0U;
  }
  else if ((result.apps1_permille <= APPS_LOGIC_INVERTER_DISABLE_PERMILLE) ||
           (result.apps2_permille <= APPS_LOGIC_INVERTER_DISABLE_PERMILLE))
  {
    state->inverter_enabled = 0U;
  }
  else if ((result.apps1_permille >= APPS_LOGIC_INVERTER_ENABLE_PERMILLE) &&
           (result.apps2_permille >= APPS_LOGIC_INVERTER_ENABLE_PERMILLE))
  {
    state->inverter_enabled = 1U;
  }

  result.mismatch_timing = state->mismatch_timing;
  result.shutdown_latched = state->shutdown_latched;
  result.inverter_enabled = state->inverter_enabled;
  return result;
}
