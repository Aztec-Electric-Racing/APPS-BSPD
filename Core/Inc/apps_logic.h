#ifndef APPS_LOGIC_H
#define APPS_LOGIC_H

#include <stdint.h>

#define APPS_LOGIC_ADC_MAX_COUNTS       4095U
#define APPS_LOGIC_DIVIDER_NUM          51U
#define APPS_LOGIC_DIVIDER_DEN          100U
#define APPS_LOGIC_MISMATCH_PERMILLE    100U
#define APPS_LOGIC_MISMATCH_TIME_MS     100U
#define APPS_LOGIC_TRIP_PERMILLE        250U
#define APPS_LOGIC_CLEAR_PERMILLE       50U
#define APPS_LOGIC_INVERTER_DISABLE_PERMILLE 20U
#define APPS_LOGIC_INVERTER_ENABLE_PERMILLE  30U

#define APPS_LOGIC_BRAKE_DIVIDER_NUM    72U
#define APPS_LOGIC_BRAKE_DIVIDER_DEN    100U
#define APPS_LOGIC_BRAKE_RELEASED_MV    490U
#define APPS_LOGIC_BRAKE_ENGAGED_MV     1240U
#define APPS_LOGIC_BRAKE_THRESHOLD_SENSOR_MV \
  ((APPS_LOGIC_BRAKE_RELEASED_MV + APPS_LOGIC_BRAKE_ENGAGED_MV) / 2U)
#define APPS_LOGIC_BRAKE_THRESHOLD_ADC_MV \
  ((APPS_LOGIC_BRAKE_THRESHOLD_SENSOR_MV * APPS_LOGIC_BRAKE_DIVIDER_NUM + \
    (APPS_LOGIC_BRAKE_DIVIDER_DEN / 2U)) / APPS_LOGIC_BRAKE_DIVIDER_DEN)
#define APPS_LOGIC_BRAKE_ENGAGED_COUNTS \
  ((APPS_LOGIC_BRAKE_THRESHOLD_ADC_MV * APPS_LOGIC_ADC_MAX_COUNTS + 1650U) / 3300U)

typedef struct {
  uint8_t mismatch_timing;
  uint8_t apps_fault;
  uint32_t mismatch_start_ms;
  uint8_t shutdown_latched;
  uint8_t inverter_enabled;
} AppsLogicState;

typedef struct {
  uint8_t sensors_valid;
  uint8_t apps_fault;
  uint8_t brake_pressed;
  uint8_t shutdown_latched;
  uint16_t apps1_permille;
  uint16_t apps2_permille;
  uint16_t throttle_permille;
  uint16_t brake_permille;
  uint16_t mismatch_permille;
  uint8_t mismatch_timing;
  uint8_t inverter_enabled;
} AppsLogicResult;

uint16_t AppsLogic_AdcToSensorCounts(uint16_t adc_counts);
uint16_t AppsLogic_Normalize(uint16_t sensor_counts, uint16_t lower,
                             uint16_t upper);
uint8_t AppsLogic_UpdateLatch(AppsLogicState *state, uint8_t sensors_valid,
                              uint8_t apps_fault, uint8_t brake_pressed,
                              uint16_t throttle_permille);
AppsLogicResult AppsLogic_Update(AppsLogicState *state,
                                 uint16_t apps1_adc,
                                 uint16_t apps2_adc,
                                 uint16_t brake_adc,
                                 uint16_t apps1_lower,
                                 uint16_t apps1_upper,
                                 uint16_t apps2_lower,
                                 uint16_t apps2_upper,
                                 uint32_t now_ms);

#endif
