/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ee.h"
#include "usbd_cdc_if.h"
#include "apps_logic.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
 uint32_t sens1Lower;
 uint32_t sens2Lower;
 uint32_t sens1Upper;
 uint32_t sens2Upper;

} Storage_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ADC_MAX_COUNTS          APPS_LOGIC_ADC_MAX_COUNTS

/* How often the console heartbeat line is printed when enabled */
#define HEARTBEAT_PERIOD_MS     1000
/* PA7 (APPS/BC_Fail): HIGH drives the isolated PM100 Enable line active-low;
 * LOW disables it. The 10k pull-down (R3) makes a Hi-Z output fail safe. */
#define INHIBIT_GPIO_PORT       GPIOA
#define INHIBIT_GPIO_PIN        GPIO_PIN_7
#define APPS_TRIP_PERMILLE      APPS_LOGIC_TRIP_PERMILLE
#define APPS_CLEAR_PERMILLE     APPS_LOGIC_CLEAR_PERMILLE

/* Converts ADC counts to millivolts at the MCU pin (before any external divider) */
#define COUNTS_TO_MV(c)         ((uint32_t)(c) * 3300U / 4095U)
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim4;

/* USER CODE BEGIN PV */
#define ADC_SCAN_CHANNELS       3U

volatile uint16_t apps1 = 0;
volatile uint16_t apps2 = 0;
volatile uint16_t brakeAdc = 0;
volatile uint32_t adcScanSequence = 0U;
uint16_t checkedApps1 = 0;
uint16_t checkedApps2 = 0;
uint16_t checkedBrakeAdc = 0;
uint32_t checkedAdcScanSequence = 0U;

//Emulated EEPROM
Storage_t ee;

//Derived from ee, recalculate with UpdateSensorRanges() whenever ee changes
uint16_t sens1Range = 0;
uint16_t sens2Range = 0;

uint8_t appsFault = 1;
uint8_t brakesPressed = 0;
uint8_t throttleBrakeLatched = 1;
uint16_t throttlePermille = 0;
uint16_t apps1Permille = 0;
uint16_t apps2Permille = 0;
uint16_t brakePermille = 0;
static AppsLogicState appsLogicState = {0U, 1U, 0U, 1U, 0U};

typedef struct
{
  const char *name;
  uint16_t apps1;
  uint16_t apps2;
  uint16_t brake;
  uint32_t tick;
  uint8_t expectedFault;
  uint8_t expectedBrake;
  uint8_t expectedEnable;
  uint8_t expectedLatch;
} SelfTestCase;

#define SELFTEST_CASE_COUNT 36U
static SelfTestCase selfTestCases[SELFTEST_CASE_COUNT];
static uint8_t selfTestActive = 0U;
static uint8_t selfTestIndex = 0U;
static AppsLogicState selfTestLogicState = {0U, 0U, 0U, 1U, 0U};

uint8_t heartbeatEnabled = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM4_Init(void);
/* USER CODE BEGIN PFP */
static void LoadDefaultCalibration(void);
static uint8_t CalibrationIsValid(void);
static void UpdateSensorRanges(void);
static void InhibitForceLow(void);
static uint16_t AdcToSensorCounts(uint16_t adcCounts);
static uint8_t AcquireAdcScan(void);
static void ReadAdcSnapshot(uint16_t *a1, uint16_t *a2, uint16_t *brake,
                            uint32_t *sequence);
static uint16_t GetSensorPermille(uint16_t sensor, uint32_t lower, uint16_t range);
static void UpdateAppsAndShutdown(void);
static void HandleConsoleCommand(const char* cmd);
static void SendStatusLine(const char* prefix);
static void RunLogicSelfTest(void);
static void ProcessLogicSelfTest(void);
static void SelfTestSetCase(uint8_t index, const char *name,
                            uint16_t a1, uint16_t a2, uint16_t brake,
                            uint32_t tick, uint8_t expectedFault,
                            uint8_t expectedBrake, uint8_t expectedEnable,
                            uint8_t expectedLatch);
static void ConsoleSendString(const char* str);
static void HandleConsoleInput(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void LoadDefaultCalibration(void)
{
  ee.sens1Lower = (uint32_t)((1.543 / 3.3) * ADC_MAX_COUNTS);
  ee.sens2Lower = (uint32_t)((0.87 / 3.3) * ADC_MAX_COUNTS);
  ee.sens1Upper = (uint32_t)((2.216 / 3.3) * ADC_MAX_COUNTS);
  ee.sens2Upper = (uint32_t)((1.543 / 3.3) * ADC_MAX_COUNTS);
}

/* Erased flash reads as 0xFFFFFFFF, so this also catches a board that has never been calibrated */
static uint8_t CalibrationIsValid(void)
{
  return (ee.sens1Lower < ee.sens1Upper) && (ee.sens1Upper <= ADC_MAX_COUNTS) &&
         (ee.sens2Lower < ee.sens2Upper) && (ee.sens2Upper <= ADC_MAX_COUNTS);
}

static void UpdateSensorRanges(void)
{
  sens1Range = (uint16_t)abs((int32_t)ee.sens1Upper - (int32_t)ee.sens1Lower);
  sens2Range = (uint16_t)abs((int32_t)ee.sens2Upper - (int32_t)ee.sens2Lower);
}

/* Drive the inhibit line low with a single register write (safe from any context). */
static void InhibitForceLow(void)
{
  INHIBIT_GPIO_PORT->BSRR = ((uint32_t)INHIBIT_GPIO_PIN) << 16U;
}

static uint16_t AdcToSensorCounts(uint16_t adcCounts)
{
  return AppsLogic_AdcToSensorCounts(adcCounts);
}

/* Poll all three configured ADC ranks as one scan; failed conversions fail closed. */
static uint8_t AcquireAdcScan(void)
{
  uint16_t samples[ADC_SCAN_CHANNELS];

  if (HAL_ADC_Start(&hadc1) != HAL_OK)
  {
    goto adc_error;
  }

  for (uint32_t rank = 0U; rank < ADC_SCAN_CHANNELS; ++rank)
  {
    if (HAL_ADC_PollForConversion(&hadc1, 2U) != HAL_OK)
    {
      (void)HAL_ADC_Stop(&hadc1);
      goto adc_error;
    }
    samples[rank] = (uint16_t)HAL_ADC_GetValue(&hadc1);
  }

  (void)HAL_ADC_Stop(&hadc1);
  apps1 = samples[0];
  apps2 = samples[1];
  brakeAdc = samples[2];
  adcScanSequence++;
  return 1U;

adc_error:
  apps1 = 0U;
  apps2 = 0U;
  brakeAdc = 0U;
  adcScanSequence++;
  return 0U;
}

/* Read the most recent completed ADC scan without an ISR interleaving. */
static void ReadAdcSnapshot(uint16_t *a1, uint16_t *a2, uint16_t *brake,
                            uint32_t *sequence)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  *a1 = apps1;
  *a2 = apps2;
  *brake = brakeAdc;
  *sequence = adcScanSequence;
  if (primask == 0U) __enable_irq();
}

static uint16_t GetSensorPermille(uint16_t sensor, uint32_t lower, uint16_t range)
{
  uint32_t upper = lower + range;
  if (upper > ADC_MAX_COUNTS) upper = ADC_MAX_COUNTS;
  return AppsLogic_Normalize(sensor, (uint16_t)lower, (uint16_t)upper);
}

/* Read the latest samples, check both APPS channels, and update the shutdown state. */
static void UpdateAppsAndShutdown(void)
{
  /* Poll once so every calculation and status field use the same conversion scan. */
  (void)AcquireAdcScan();
  uint16_t brakeSnapshot;
  ReadAdcSnapshot(&checkedApps1, &checkedApps2, &brakeSnapshot,
                  &checkedAdcScanSequence);
  checkedBrakeAdc = brakeSnapshot;
  AppsLogicResult result = AppsLogic_Update(
      &appsLogicState, checkedApps1, checkedApps2, brakeSnapshot,
      (uint16_t)ee.sens1Lower, (uint16_t)ee.sens1Upper,
      (uint16_t)ee.sens2Lower, (uint16_t)ee.sens2Upper, HAL_GetTick());
  appsFault = result.apps_fault;
  brakesPressed = result.brake_pressed;
  throttleBrakeLatched = result.shutdown_latched;
  apps1Permille = result.apps1_permille;
  apps2Permille = result.apps2_permille;
  throttlePermille = result.throttle_permille;
  brakePermille = result.brake_permille;

  /* PA7 HIGH drives the isolated PM100 Enable line active-low. */
  HAL_GPIO_WritePin(INHIBIT_GPIO_PORT, INHIBIT_GPIO_PIN,
                    result.inverter_enabled ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void SendStatusLine(const char* prefix)
{
  char msg[768];
  uint16_t adc1 = checkedApps1;
  uint16_t adc2 = checkedApps2;
  uint16_t sensor1 = AdcToSensorCounts(adc1);
  uint16_t sensor2 = AdcToSensorCounts(adc2);
  int32_t measuredDiffCounts = (int32_t)sensor1 - (int32_t)sensor2;
  int32_t measuredDiffMv = (measuredDiffCounts * 3300L) / ADC_MAX_COUNTS;
  uint16_t travel1 = GetSensorPermille(sensor1, ee.sens1Lower, sens1Range);
  uint16_t travel2 = GetSensorPermille(sensor2, ee.sens2Lower, sens2Range);
  uint16_t mismatchPermille = (travel1 > travel2) ?
      (travel1 - travel2) : (travel2 - travel1);
  uint8_t diagnosticSensorsValid =
      (ee.sens1Lower <= sensor1) && (sensor1 <= ee.sens1Upper) &&
      (ee.sens2Lower <= sensor2) && (sensor2 <= ee.sens2Upper);
  const char *mismatchState = !diagnosticSensorsValid ? "N/A" :
      (appsLogicState.mismatch_timing ? (appsFault ? "FAULT" : "PENDING") : "OK");
  const char *pm100EnableRequest = appsLogicState.inverter_enabled ?
      "ENABLED" : "DISABLED";
  const char *pa7Command = appsLogicState.inverter_enabled ? "HIGH" : "LOW";
  const char *pa7Read = (HAL_GPIO_ReadPin(INHIBIT_GPIO_PORT, INHIBIT_GPIO_PIN) == GPIO_PIN_SET) ?
      "HIGH" : "LOW";

  snprintf(msg, sizeof(msg),
           "%s up %lus | ADC scan %lu | APPS: %s | Travel estimate: APPS1 %u.%u%%, APPS2 %u.%u%% | Throttle estimate: %u.%u%% | Mismatch: %u.%u pp (%s) | Brake: %s (ADC %u.%u%% FS) | Safety latch: %s | PM100 enable request: %s | PA7 commanded: %s | PA7 read: %s\r\n"
           "ADC pins: PC4/APPS1=%u counts (%lumV), PC5/APPS2=%u counts (%lumV), PA3/Brake=%u counts\r\n"
           "APPS sensor-side (divider compensated): APPS1=%lumV [LOW %lumV, HIGH %lumV]; APPS2=%lumV [LOW %lumV, HIGH %lumV]\r\n"
           "Sensor voltage delta (APPS1-APPS2; not the plausibility metric): %+ldmV\r\n\r\n",
           prefix, HAL_GetTick() / 1000, checkedAdcScanSequence,
           appsFault ? "FAULT" : "OK",
           travel1 / 10U, travel1 % 10U, travel2 / 10U, travel2 % 10U,
           throttlePermille / 10U, throttlePermille % 10U,
           mismatchPermille / 10U, mismatchPermille % 10U, mismatchState,
           brakesPressed ? "PRESSED" : "released", brakePermille / 10U, brakePermille % 10U,
           throttleBrakeLatched ? "SET" : "CLEAR",
           pm100EnableRequest, pa7Command, pa7Read,
           adc1, COUNTS_TO_MV(adc1), adc2, COUNTS_TO_MV(adc2), checkedBrakeAdc,
           COUNTS_TO_MV(sensor1), COUNTS_TO_MV(ee.sens1Lower), COUNTS_TO_MV(ee.sens1Upper),
           COUNTS_TO_MV(sensor2), COUNTS_TO_MV(ee.sens2Lower), COUNTS_TO_MV(ee.sens2Upper),
           (long)measuredDiffMv);
  ConsoleSendString(msg);
}

static void ConsoleSendString(const char* str)
{
  /* The USB host may open CDC without asserting DTR. Let CDC_SendString()
   * decide whether the device is configured; do not silently drop replies. */
  (void)CDC_SendString(str);
}

static uint16_t SelfTestAdcAtTravel(uint16_t lower, uint16_t upper,
                                    uint16_t targetPermille)
{
  uint16_t bestAdc = 0U;
  uint16_t bestError = UINT16_MAX;
  for (uint32_t adc = 0U; adc <= ADC_MAX_COUNTS; ++adc)
  {
    uint16_t sensor = AdcToSensorCounts((uint16_t)adc);
    if ((sensor < lower) || (sensor > upper)) continue;
    uint16_t travel = AppsLogic_Normalize(sensor, lower, upper);
    uint16_t error = (travel > targetPermille) ?
                     (travel - targetPermille) : (targetPermille - travel);
    if (error < bestError)
    {
      bestError = error;
      bestAdc = (uint16_t)adc;
      if (error == 0U) break;
    }
  }
  return bestAdc;
}

static uint16_t SelfTestAdcAtOrAboveTravel(uint16_t lower, uint16_t upper,
                                           uint16_t targetPermille)
{
  for (uint32_t adc = 0U; adc <= ADC_MAX_COUNTS; ++adc)
  {
    uint16_t sensor = AdcToSensorCounts((uint16_t)adc);
    if ((sensor >= lower) && (sensor <= upper) &&
        (AppsLogic_Normalize(sensor, lower, upper) >= targetPermille))
      return (uint16_t)adc;
  }
  return ADC_MAX_COUNTS;
}

static uint16_t SelfTestAdcAtOrBelowTravel(uint16_t lower, uint16_t upper,
                                           uint16_t targetPermille)
{
  uint16_t bestAdc = 0U;
  uint16_t bestTravel = 0U;
  for (uint32_t adc = 0U; adc <= ADC_MAX_COUNTS; ++adc)
  {
    uint16_t sensor = AdcToSensorCounts((uint16_t)adc);
    uint16_t travel = AppsLogic_Normalize(sensor, lower, upper);
    if ((sensor >= lower) && (sensor <= upper) &&
        (travel <= targetPermille) && (travel >= bestTravel))
    {
      bestAdc = (uint16_t)adc;
      bestTravel = travel;
    }
  }
  return bestAdc;
}

static void SelfTestCsvRow(const SelfTestCase *testCase, AppsLogicState *state)
{
  char row[192];
  AppsLogicResult r = AppsLogic_Update(
      state, testCase->apps1, testCase->apps2, testCase->brake,
      (uint16_t)ee.sens1Lower, (uint16_t)ee.sens1Upper,
      (uint16_t)ee.sens2Lower, (uint16_t)ee.sens2Upper, testCase->tick);
  uint8_t pass = (r.apps_fault == testCase->expectedFault) &&
                 (r.brake_pressed == testCase->expectedBrake) &&
                 (r.inverter_enabled == testCase->expectedEnable) &&
                 (r.shutdown_latched == testCase->expectedLatch);
  snprintf(row, sizeof(row),
      "%s,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u.%u,%u,%s\r\n",
      testCase->name, testCase->apps1, testCase->apps2, testCase->brake,
      testCase->expectedFault, r.apps_fault,
      testCase->expectedBrake, r.brake_pressed,
      testCase->expectedEnable, r.inverter_enabled,
      testCase->expectedLatch, r.shutdown_latched,
      r.apps1_permille, r.apps2_permille, r.mismatch_permille,
      r.mismatch_permille / 10U, r.mismatch_permille % 10U,
      r.mismatch_timing, pass ? "PASS" : "FAIL");
  ConsoleSendString(row);
}

static void SelfTestSetCase(uint8_t index, const char *name,
                            uint16_t a1, uint16_t a2, uint16_t brake,
                            uint32_t tick, uint8_t expectedFault,
                            uint8_t expectedBrake, uint8_t expectedEnable,
                            uint8_t expectedLatch)
{
  SelfTestCase *testCase = &selfTestCases[index];
  testCase->name = name;
  testCase->apps1 = a1;
  testCase->apps2 = a2;
  testCase->brake = brake;
  testCase->tick = tick;
  testCase->expectedFault = expectedFault;
  testCase->expectedBrake = expectedBrake;
  testCase->expectedEnable = expectedEnable;
  testCase->expectedLatch = expectedLatch;
}

/* Runs only against a private logic state and never writes the real PA7 output. */
static void RunLogicSelfTest(void)
{
  selfTestLogicState = (AppsLogicState){0U, 0U, 0U, 1U, 0U};
  selfTestIndex = 0U;
  uint16_t a1_0 = SelfTestAdcAtTravel((uint16_t)ee.sens1Lower,
                                      (uint16_t)ee.sens1Upper, 0U);
  uint16_t a2_0 = SelfTestAdcAtTravel((uint16_t)ee.sens2Lower,
                                      (uint16_t)ee.sens2Upper, 0U);
  uint16_t a1_5 = SelfTestAdcAtOrAboveTravel((uint16_t)ee.sens1Lower,
                                             (uint16_t)ee.sens1Upper, 50U);
  uint16_t a2_5 = SelfTestAdcAtOrAboveTravel((uint16_t)ee.sens2Lower,
                                             (uint16_t)ee.sens2Upper, 50U);
  uint16_t a1_2pct = SelfTestAdcAtOrBelowTravel((uint16_t)ee.sens1Lower,
                                               (uint16_t)ee.sens1Upper, 20U);
  uint16_t a1_2_5pct = SelfTestAdcAtTravel((uint16_t)ee.sens1Lower,
                                           (uint16_t)ee.sens1Upper, 25U);
  uint16_t a2_2_5pct = SelfTestAdcAtTravel((uint16_t)ee.sens2Lower,
                                           (uint16_t)ee.sens2Upper, 25U);
  uint16_t a2_4pct = SelfTestAdcAtTravel((uint16_t)ee.sens2Lower,
                                         (uint16_t)ee.sens2Upper, 40U);
  uint16_t a1_3pct = SelfTestAdcAtOrAboveTravel((uint16_t)ee.sens1Lower,
                                                (uint16_t)ee.sens1Upper, 30U);
  uint16_t a2_3pct = SelfTestAdcAtOrAboveTravel((uint16_t)ee.sens2Lower,
                                                (uint16_t)ee.sens2Upper, 30U);
  uint16_t a1_100 = SelfTestAdcAtTravel((uint16_t)ee.sens1Lower,
                                        (uint16_t)ee.sens1Upper, 1000U);
  uint16_t a2_100 = SelfTestAdcAtTravel((uint16_t)ee.sens2Lower,
                                        (uint16_t)ee.sens2Upper, 1000U);
  uint16_t a1_24 = SelfTestAdcAtTravel((uint16_t)ee.sens1Lower,
                                       (uint16_t)ee.sens1Upper, 240U);
  uint16_t a2_24 = SelfTestAdcAtTravel((uint16_t)ee.sens2Lower,
                                       (uint16_t)ee.sens2Upper, 240U);
  uint16_t a1_25 = SelfTestAdcAtTravel((uint16_t)ee.sens1Lower,
                                       (uint16_t)ee.sens1Upper, 250U);
  uint16_t a2_25 = SelfTestAdcAtTravel((uint16_t)ee.sens2Lower,
                                       (uint16_t)ee.sens2Upper, 250U);
  uint16_t a1_26 = SelfTestAdcAtTravel((uint16_t)ee.sens1Lower,
                                       (uint16_t)ee.sens1Upper, 260U);
  uint16_t a2_26 = SelfTestAdcAtTravel((uint16_t)ee.sens2Lower,
                                       (uint16_t)ee.sens2Upper, 260U);
  uint16_t a1_40 = SelfTestAdcAtTravel((uint16_t)ee.sens1Lower,
                                       (uint16_t)ee.sens1Upper, 400U);
  uint16_t a2_40 = SelfTestAdcAtTravel((uint16_t)ee.sens2Lower,
                                       (uint16_t)ee.sens2Upper, 400U);
  uint16_t a2_55 = SelfTestAdcAtTravel((uint16_t)ee.sens2Lower,
                                       (uint16_t)ee.sens2Upper, 550U);
  uint16_t brakeLow = APPS_LOGIC_BRAKE_ENGAGED_COUNTS - 1U;
  uint16_t brakeHigh = APPS_LOGIC_BRAKE_ENGAGED_COUNTS;

  ConsoleSendString("case,apps1_adc,apps2_adc,brake_adc,expected_apps_fault,actual_apps_fault,expected_brake_pressed,actual_brake_pressed,expected_enable,actual_enable,expected_latch,actual_latch,apps1_permille,apps2_permille,mismatch_permille,mismatch_percentage_points,mismatch_timing,result\r\n");
  uint8_t i = 0U;
  SelfTestSetCase(i++, "released_0pct", a1_0, a2_0, brakeLow, 0U, 0U, 0U, 0U, 0U);
  SelfTestSetCase(i++, "normal_25pct", a1_25, a2_25, brakeLow, 1U, 0U, 0U, 1U, 0U);
  SelfTestSetCase(i++, "full_travel_no_brake", a1_100, a2_100, brakeLow, 2U, 0U, 0U, 1U, 0U);
  SelfTestSetCase(i++, "brake_at_24pct", a1_24, a2_24, brakeHigh, 3U, 0U, 1U, 1U, 0U);
  SelfTestSetCase(i++, "brake_at_25pct", a1_25, a2_25, brakeHigh, 4U, 0U, 1U, 1U, 0U);
  SelfTestSetCase(i++, "brake_above_25pct", a1_26, a2_26, brakeHigh, 5U, 0U, 1U, 0U, 1U);
  SelfTestSetCase(i++, "latched_brake_released", a1_26, a2_26, brakeLow, 6U, 0U, 0U, 0U, 1U);
  SelfTestSetCase(i++, "clear_at_or_above_5pct", a1_5, a2_5, brakeLow, 7U, 0U, 0U, 0U, 1U);
  SelfTestSetCase(i++, "clear_below_5pct", a1_0, a2_0, brakeLow, 8U, 0U, 0U, 0U, 0U);
  SelfTestSetCase(i++, "apps1_below_range", 0U, a2_40, brakeLow, 9U, 1U, 0U, 0U, 1U);
  SelfTestSetCase(i++, "apps1_above_range", 4095U, a2_40, brakeLow, 10U, 1U, 0U, 0U, 1U);
  SelfTestSetCase(i++, "apps2_below_range", a1_40, 0U, brakeLow, 11U, 1U, 0U, 0U, 1U);
  SelfTestSetCase(i++, "apps2_above_range", a1_40, 4095U, brakeLow, 12U, 1U, 0U, 0U, 1U);
  SelfTestSetCase(i++, "recover_to_agreement", a1_0, a2_0, brakeLow, 13U, 0U, 0U, 0U, 0U);
  SelfTestSetCase(i++, "mismatch_pending_0ms", a1_40, a2_55, brakeLow, 1000U, 0U, 0U, 0U, 0U);
  SelfTestSetCase(i++, "mismatch_pending_100ms", a1_40, a2_55, brakeLow, 1100U, 0U, 0U, 0U, 0U);
  SelfTestSetCase(i++, "mismatch_fault_101ms", a1_40, a2_55, brakeLow, 1101U, 1U, 0U, 0U, 1U);
  SelfTestSetCase(i++, "short_mismatch_start", a1_0, a2_0, brakeLow, 2000U, 0U, 0U, 0U, 0U);
  SelfTestSetCase(i++, "short_mismatch_pending", a1_40, a2_55, brakeLow, 2010U, 0U, 0U, 0U, 0U);
  SelfTestSetCase(i++, "short_mismatch_resolved", a1_40, a2_40, brakeLow, 2050U, 0U, 0U, 1U, 0U);
  SelfTestSetCase(i++, "brake_just_below_threshold", a1_0, a2_0, brakeLow, 2051U, 0U, 0U, 0U, 0U);
  SelfTestSetCase(i++, "brake_at_threshold", a1_0, a2_0, brakeHigh, 2052U, 0U, 1U, 0U, 0U);
  SelfTestSetCase(i++, "brake_sweep_770", a1_0, a2_0, 770U, 2053U, 0U, 0U, 0U, 0U);
  SelfTestSetCase(i++, "brake_sweep_771", a1_0, a2_0, 771U, 2054U, 0U, 0U, 0U, 0U);
  SelfTestSetCase(i++, "brake_sweep_772", a1_0, a2_0, 772U, 2055U, 0U, 0U, 0U, 0U);
  SelfTestSetCase(i++, "brake_sweep_773", a1_0, a2_0, 773U, 2056U, 0U, 1U, 0U, 0U);
  SelfTestSetCase(i++, "brake_sweep_774", a1_0, a2_0, 774U, 2057U, 0U, 1U, 0U, 0U);
  SelfTestSetCase(i++, "noise_below_trip", (uint16_t)(a1_25 + 1U),
                  (uint16_t)(a2_25 + 1U), 772U, 2058U, 0U, 0U, 1U, 0U);
  SelfTestSetCase(i++, "noise_crosses_trip", (uint16_t)(a1_25 + 1U),
                  (uint16_t)(a2_25 + 1U), 773U, 2059U, 0U, 1U, 0U, 1U);
  SelfTestSetCase(i++, "noise_falls_below_latched", (uint16_t)(a1_25 + 1U),
                  (uint16_t)(a2_25 + 1U), 772U, 2060U, 0U, 0U, 0U, 1U);
  SelfTestSetCase(i++, "enable_hyst_reset_below_5pct", a1_0, a2_0,
                  brakeLow, 2061U, 0U, 0U, 0U, 0U);
  SelfTestSetCase(i++, "enable_requires_both_3pct", a1_2pct, a2_4pct,
                  brakeLow, 2062U, 0U, 0U, 0U, 0U);
  SelfTestSetCase(i++, "enable_band_2_5pct_from_off", a1_2_5pct, a2_2_5pct,
                  brakeLow, 2063U, 0U, 0U, 0U, 0U);
  SelfTestSetCase(i++, "enable_at_or_above_3pct", a1_3pct, a2_3pct,
                  brakeLow, 2064U, 0U, 0U, 1U, 0U);
  SelfTestSetCase(i++, "enable_band_one_2_5_one_4pct", a1_2_5pct, a2_4pct,
                  brakeLow, 2065U, 0U, 0U, 1U, 0U);
  SelfTestSetCase(i++, "disable_one_at_or_below_2pct", a1_2pct, a2_4pct,
                  brakeLow, 2066U, 0U, 0U, 0U, 0U);
  selfTestActive = 1U;
}

static void ProcessLogicSelfTest(void)
{
  if (!selfTestActive) return;
  SelfTestCsvRow(&selfTestCases[selfTestIndex], &selfTestLogicState);
  selfTestIndex++;
  if (selfTestIndex >= SELFTEST_CASE_COUNT) selfTestActive = 0U;
}

static void HandleConsoleInput(void)
{
  if (DataReceivedFlag)
  {
    char command[USER_RX_BUFFER_SIZE];
    uint32_t length = UserRxLength;
    if (length >= sizeof(command)) length = sizeof(command) - 1U;
    memcpy(command, UserRxBuffer, length);
    command[length] = '\0';
    DataReceivedFlag = 0;
    HandleConsoleCommand(command);
  }
}

static void HandleConsoleCommand(const char* cmd)
{
  char msg[128];

  if (strcmp(cmd, "HELP") == 0)
  {
    ConsoleSendString("Commands:\r\n"
                   "  PING            Reply PONG\r\n"
                   "  READ            Raw ADC counts for APPS1/APPS2\r\n"
                   "  STATUS          APPS, brake, throttle-latch, and limits\r\n"
                   "  SELFTEST        Simulated logic checks; CSV results over USB\r\n"
                   "  GETSAVED        Show saved calibration\r\n"
                   "  SAVE LOWER      Save current pedal position as lower limit\r\n"
                   "  SAVE UPPER      Save current pedal position as upper limit\r\n"
                   "  HEARTBEAT ON    Print STATUS every second (default off)\r\n"
                   "  HEARTBEAT OFF   Stop the periodic STATUS line\r\n");
  }
  else if (strcmp(cmd, "STATUS") == 0)
  {
    SendStatusLine("STATUS");
  }
  else if (strcmp(cmd, "HEARTBEAT ON") == 0 || strcmp(cmd, "HEARTBEAT OFF") == 0)
  {
    heartbeatEnabled = (strcmp(cmd, "HEARTBEAT ON") == 0);
    ConsoleSendString(heartbeatEnabled ? "Heartbeat on.\r\n" : "Heartbeat off.\r\n");
  }
  else if (strcmp(cmd, "PING") == 0)
  {
    ConsoleSendString("PONG\r\n");
  }
  else if (strcmp(cmd, "SELFTEST") == 0)
  {
    RunLogicSelfTest();
  }
  else if (strcmp(cmd, "READ") == 0)
  {
    uint16_t readApps1;
    uint16_t readApps2;
    uint16_t readBrake;
    uint32_t readSequence;
    ReadAdcSnapshot(&readApps1, &readApps2, &readBrake, &readSequence);
    snprintf(msg, sizeof(msg),
             "ADC scan %lu; APPS1=%u, APPS2=%u, Brake=%u | checked scan %lu: [%u, %u, %u]\r\n",
             readSequence,
             readApps1, readApps2, readBrake,
             checkedAdcScanSequence,
             checkedApps1, checkedApps2, checkedBrakeAdc);
    ConsoleSendString(msg);
  }
  else if (strcmp(cmd, "SAVE UPPER") == 0 || strcmp(cmd, "SAVE LOWER") == 0)
  {
    // Store sensor-side counts after compensating for the APPS input divider.
    // Note: erasing the 128K sector stalls the CPU for ~1-2s, so the inhibit is forced low first.
    uint8_t upper = (strcmp(cmd, "SAVE UPPER") == 0);
    uint16_t saveApps1;
    uint16_t saveApps2;
    uint16_t saveBrake;
    uint32_t saveSequence;
    ReadAdcSnapshot(&saveApps1, &saveApps2, &saveBrake, &saveSequence);
    (void)saveBrake;
    (void)saveSequence;
    Storage_t previous = ee;
    if (upper)
    {
      ee.sens1Upper = AdcToSensorCounts(saveApps1);
      ee.sens2Upper = AdcToSensorCounts(saveApps2);
    }
    else
    {
      ee.sens1Lower = AdcToSensorCounts(saveApps1);
      ee.sens2Lower = AdcToSensorCounts(saveApps2);
    }

    if (!CalibrationIsValid())
    {
      ee = previous;
      ConsoleSendString("ERROR: lower must be below upper, calibration not saved.\r\n");
    }
    else if (InhibitForceLow(), !ee_write())
    {
      ee = previous; /* keep RAM calibration identical to what is in flash */
      ConsoleSendString("ERROR: flash write failed.\r\n");
    }
    else
    {
      UpdateSensorRanges();
      snprintf(msg, sizeof(msg), "SAVED %s1=%lu, %s2=%lu\r\n",
               upper ? "Upper" : "Lower", upper ? ee.sens1Upper : ee.sens1Lower,
               upper ? "Upper" : "Lower", upper ? ee.sens2Upper : ee.sens2Lower);
      ConsoleSendString(msg);
    }
  }
  else if (strcmp(cmd, "GETSAVED") == 0)
  {
    snprintf(msg, sizeof(msg), "Saved Upper1=%lu, Saved Upper2=%lu, Saved Lower1=%lu, Saved Lower2=%lu\r\n",
             ee.sens1Upper, ee.sens2Upper, ee.sens1Lower, ee.sens2Lower);
    ConsoleSendString(msg);
  }
  else
  {
    ConsoleSendString("Unknown command. Type HELP.\r\n");
  }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USB_DEVICE_Init();
  MX_ADC1_Init();
  MX_TIM2_Init();
  MX_TIM4_Init();
  /* USER CODE BEGIN 2 */
  // Inhibit (PA7) is already low from MX_GPIO_Init: stay shut down until calibration is loaded
  // Pump (PB3/TIM2_CH2) and fan (PB6/TIM4_CH1) PWM, 32 kHz / 50%
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);

  HAL_Delay(1000);

  // Load calibration from flash. Only fall back to (and write) the defaults when
  // flash is blank/invalid, so a USB calibration isn't overwritten on every boot.
  if (!ee_init(&ee, sizeof(Storage_t)))
  {
    Error_Handler();
  }
  ee_read();
  if (!CalibrationIsValid())
  {
    LoadDefaultCalibration();
    InhibitForceLow();
    ee_write();
  }
  UpdateSensorRanges();

  /*IMPORTANT: Should probably move off of Emulated EEPROM to save memory life. I was reasearching
   * and it seemed as if there was a way to write to flash as long as it was empty. Just have a bunch of
   * indexed entries in the sector and only erase it and rewrite once it is full. Use the highest indexed value.
   * Currently the EEPROM has to erase every time we write I believe even though we only use a small amount of the sector most likely */
  uint32_t lastHeartbeat = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    UpdateAppsAndShutdown();

    // Greet USB CDC terminals when they open, even if the firmware booted first.
    if (UsbPortJustOpened)
    {
      UsbPortJustOpened = 0U;
      (void)CDC_SendString("\r\n=== AER APPS-BSPD firmware, built " __DATE__ " " __TIME__ " ===\r\n"
                           "USB serial OK. Type HELP for commands.\r\n");
    }

    if (heartbeatEnabled && (HAL_GetTick() - lastHeartbeat >= HEARTBEAT_PERIOD_MS))
    {
      lastHeartbeat = HAL_GetTick();
      SendStatusLine(UsbPortOpen ? "[USB OK]" : "[CONSOLE]");
    }

    HandleConsoleInput();
    ProcessLogicSelfTest();
    CDC_ProcessTx();
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 192;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ENABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 3;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_14;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_480CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_15;
  sConfig.Rank = 2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_3;
  sConfig.Rank = 3;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 1499;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 750;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 1499;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 750;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */
  HAL_TIM_MspPostInit(&htim4);

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA2_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_RESET);

  /*Configure GPIO pin : PA7 */
  GPIO_InitStruct.Pin = GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  InhibitForceLow();
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
